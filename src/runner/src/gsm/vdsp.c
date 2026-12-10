/* SPDX-License-Identifier: GPL-2.0-or-later */
/* vdsp.c — virtual GSM cell served at the DSP block interface of the DSP stub (--cell, vdsp.h).
 *
 * The EL71's own L1/RR/MM/CC run unchanged.  The DSP stub (dev/baseband.c) passes every pipe-0 modem command here and
 * ORs our bits into COM_STATUS (F6000024); results go into the shared RAM fields the L1 reads.  Protocol taken from a
 * reference trace of the real DSP code in pmb887x-emu-web (EL71 registering on qemu's cell, ARM and DSP side of the
 * interface, 2026-12-09) and ghidra-el71/gsm-virtual-l1.txt:
 *   measurements  F6001180..1184, F6001188..118E: level words, bit 15 = consumed by the L1 (it ORs it in); the DSP
 *                 writes fresh values.  With none (stub: 0 / 0x8000) RR never starts a cell search (no FC_INIT).
 *   FC_INIT (1)   +5 ms COM_STATUS |= 0x18; +27 ms FCCH result 10B2 = 2 (found), 10B4 position, 10B6 level,
 *                 10B8/10BA frequency, bits cleared; +31 ms bit 3 again: SCH result 10C6..10E6 (10E2 = 0 CRC ok,
 *                 10E0 = 0 errors, 10E4/10E6 = SCH information: BSIC + FN), cleared 0.5 ms later.
 *   CCH_RX (7)    +6 ms |= 0x20; +20 ms block (23 bytes) at 11B6..11CC, 11B4 status (bit 1 = CRC bad), 11B2 errors,
 *                 bit cleared.  Idle mode: args 1016/1018 = 1/1 BCCH, 2/3 paging block, 3/0 other CCCH; dedicated
 *                 (args 0/0): FN mod 51 of the block in 1006 (written by the L1) -> CCCH / SDCCH / SACCH.
 *   CCH_TX (8)    uplink block (LAPDm or SACCH) at 119A..11B0.
 *   RACH          no command: the L1 writes 1196 = RA, then 1190 = 1 (send); polled every TDMA frame here.
 * The cell itself: SI1-4 of qemu's gsm-bts cell (the blocks the real DSP decoded, trace) with our LAI, and the
 * dedicated side of gsmnet's dspfake cell (vnet.inc: LAPDm, LU, CM service, CC, SMS, USSD; it ran on a real EL71),
 * whose bridge mailbox (VnBox) is connected to the Nokia modem (modem.h): calls/SMS of EL71 go to the real network.
 * Combined CCCH (51-multiframe): BCCH 2-5, CCCH 6-9, 12-15, 16-19, SDCCH/4 sub 0 at 22-25, SACCH sub 0 at 42-45
 * (even multiframes). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "dev.h"
#include "log.h"
#include "mem.h"
#include "timers.h"
#include "modem.h"
#include "simcard.h"
#include "vdsp.h"

/* ---- constants vnet.inc needs (GSM 04.06 / 04.08, values as qemu hw/gsm) ---- */
#define GSM48_PD_RR 0x06
#define GSM48_PD_MM 0x05
#define GSM48_MT_RR_CHANNEL_RELEASE 0x0D
#define GSM48_MT_RR_PAGING_REQUEST_1 0x21
#define GSM48_RR_CAUSE_NORMAL 0x00
#define GSM48_LAI_BYTES 5
#define LAPDM_CONTROL_PF 0x10
#define LAPDM_CONTROL_RR 0x01
#define LAPDM_CONTROL_SABM 0x2F
#define LAPDM_CONTROL_UA 0x63
#define LAPDM_CONTROL_DISC 0x43
#define LAPDM_CONTROL_UI 0x03
#define LAPDM_SDCCH_INFO_BYTES 20
#define LAPDM_N200 8
#define GSM_MACBLOCK_PADDING 0x2B
#define GSM_XCCH_BLOCK_BYTES 23

const char *cell_opt;

static struct {
    bool on;
    uint16_t *shm;              /* F6001000.. as halfwords */
    uint32_t status;            /* our COM_STATUS bits */
    htimer_t *t_tick, *t_fc[4], *t_rx[2];
    unsigned mcc, mnc, mnc_len, lac, ci;
    int level;                  /* measurement word for every carrier (0x180 = strong) */
    unsigned si_rot, sacch_rot;
    uint8_t rx_block[23];
    uint16_t rx_status;
    uint32_t fn;                /* our idea of the cell FN (from the L1 counters) */
    uint64_t n_fc, n_rx, n_tx, n_rach, n_meas;
    uint8_t ccch_q[4][23];
    unsigned ccch_n;
    char name_long[33], name_short[17];
    bool name_fixed;            /* name= given */
    bool plmn_fixed;            /* plmn= given: do not follow the modem's network */
    bool tch;                   /* the L1 runs TCH/F (cmd 9) */
    unsigned tch_frame;
    uint64_t n_facch_dl, n_facch_ul;
    bool loop;                  /* --cell ...,loop: no modem, the cell answers every call itself (PC tests) */
    uint64_t loop_alert, loop_conn;
} V = { .level = 0x03B4, .mcc = 1, .mnc = 1, .mnc_len = 2, .lac = 1, .ci = 0 };

#define W(off) V.shm[(off) / 2]          /* shared RAM halfword at F6001000 + off */
#define L1FN 0xA8EA29D0u                 /* L1 frame struct: +10 FN mod 1326 (u16), +12 T1 (u16) */
#define HYPER 2715648u

static uint32_t l1_fn(void)
{
    if (!mem_readable(L1FN, 0x14)) return 0;
    uint16_t m1326 = *(volatile uint16_t *)(uintptr_t)(L1FN + 0x10), t1 = *(volatile uint16_t *)(uintptr_t)(L1FN + 0x12);
    return ((uint32_t)t1 * 1326u + m1326) % HYPER;
}

/* ---- cell identity ---- */
static void gsm_bts_encode_lai(uint8_t lai[5])
{
    unsigned m1 = V.mcc / 100 % 10, m2 = V.mcc / 10 % 10, m3 = V.mcc % 10;
    unsigned n1, n2, n3;
    if (V.mnc_len == 3) { n1 = V.mnc / 100 % 10; n2 = V.mnc / 10 % 10; n3 = V.mnc % 10; }
    else { n1 = V.mnc / 10 % 10; n2 = V.mnc % 10; n3 = 0xF; }
    lai[0] = (uint8_t)(m2 << 4 | m1);
    lai[1] = (uint8_t)(n3 << 4 | m3);
    lai[2] = (uint8_t)(n2 << 4 | n1);
    lai[3] = (uint8_t)(V.lac >> 8);
    lai[4] = (uint8_t)V.lac;
}

static void vn_mm_info_any(void *n);      /* vnet.inc's LU accept calls vn_mm_info(n) */
#define vn_mm_info(n) vn_mm_info_any(n)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"   /* TCH parts of vnet.inc: not wired yet */
#include "vnet.inc"
#pragma GCC diagnostic pop
#undef vn_mm_info

static VNet net;

/* GSM 7-bit packing (ASCII subset) for MM INFORMATION network names */
static size_t pack7(const char *s, uint8_t *out, unsigned *spare)
{
    size_t n = strlen(s), bits = 0, o = 0;
    memset(out, 0, 32);
    for (size_t i = 0; i < n && i < 32; i++) {
        uint8_t c = (uint8_t)s[i] & 0x7F;
        if (c == '@') c = 0;
        out[bits / 8] |= (uint8_t)(c << (bits % 8));
        if (bits % 8 > 1) out[bits / 8 + 1] |= (uint8_t)(c >> (8 - bits % 8));
        bits += 7;
    }
    o = (bits + 7) / 8;
    *spare = (unsigned)(o * 8 - bits);
    return o;
}
static void vn_mm_info_any(void *np)
{
    VNet *n = np;
    uint8_t m[80], p[32];
    size_t o = 0, k;
    unsigned sp;
    m[o++] = GSM48_PD_MM;
    m[o++] = 0x32;                                  /* MM INFORMATION */
    const char *full = V.name_long[0] ? V.name_long : "EL71 cell", *sh = V.name_short[0] ? V.name_short : full;
    k = pack7(full, p, &sp);
    m[o++] = 0x43; m[o++] = (uint8_t)(1 + k); m[o++] = (uint8_t)(0x80 | sp); memcpy(&m[o], p, k); o += k;
    k = pack7(sh, p, &sp);
    m[o++] = 0x45; m[o++] = (uint8_t)(1 + k); m[o++] = (uint8_t)(0x80 | sp); memcpy(&m[o], p, k); o += k;
    vn_queue(n, 0, m, o);
}

/* ---- BCCH: the qemu cell's SI1-4 (as decoded by the real DSP, reference trace) with our LAI / CI ---- */
static const uint8_t SI1[23] = { 0x55, 0x06, 0x19, 0x8f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xe5, 0, 0, 0x2b };
static const uint8_t SI2[23] = { 0x59, 0x06, 0x1a, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xe5, 0, 0 };
static const uint8_t SI3[23] = { 0x49, 0x06, 0x1b, 0, 0, 0, 0xf1, 0x10, 0, 0x01, 0xc9, 0, 0, 0x2f, 0x45, 0x40, 0xe5, 0, 0,
                                 0x2c, 0x2b, 0x2b, 0x2b };
static const uint8_t SI4[23] = { 0x31, 0x06, 0x1c, 0, 0xf1, 0x10, 0, 0x01, 0x45, 0x40, 0xe5, 0, 0, 0x01, 0x2b, 0x2b, 0x2b,
                                 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b };
static const uint8_t PAGING_EMPTY[23] = { 0x15, 0x06, 0x21, 0x00, 0x01, 0xf0, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b,
                                          0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b };
/* SACCH: L1 header (MS power 5, TA 0) + LAPDm UI + SI5 / SI6 */
static const uint8_t SI5[23] = { 0x05, 0x00, 0x03, 0x03, 0x49, 0x06, 0x1d, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t SI6[23] = { 0x05, 0x00, 0x03, 0x03, 0x49, 0x06, 0x1e, 0x00, 0x00, 0x00, 0xf1, 0x10, 0x00, 0x01, 0x2f, 0xff,
                                 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b };

static void bcch_block(uint8_t *b)
{
    static const uint8_t *const rot[4] = { SI1, SI2, SI3, SI4 };
    memcpy(b, rot[V.si_rot++ % 4], 23);
    if (b[2] == 0x1b) { b[3] = (uint8_t)(V.ci >> 8); b[4] = (uint8_t)V.ci; gsm_bts_encode_lai(&b[5]); }
    if (b[2] == 0x1c) gsm_bts_encode_lai(&b[3]);
}

static unsigned ccch_polls;            /* vn_poll calls from CCCH blocks since the last SDCCH block */
static void ccch_block(uint8_t *b)
{
    vn_poll(&net);
    ccch_polls++;
    if (V.ccch_n) {
        memcpy(b, V.ccch_q[0], 23);
        memmove(V.ccch_q[0], V.ccch_q[1], sizeof V.ccch_q[0] * (V.ccch_n - 1));
        V.ccch_n--;
        return;
    }
    if (net.page_left) { net.page_left--; vn_paging(&net, b); return; }
    memcpy(b, PAGING_EMPTY, 23);
}

static void sacch_block(uint8_t *b)
{
    memcpy(b, (V.sacch_rot++ & 1) ? SI6 : SI5, 23);
    if (b[6] == 0x1e) { b[7] = (uint8_t)(V.ci >> 8); b[8] = (uint8_t)V.ci; gsm_bts_encode_lai(&b[9]); }
}

/* IMMEDIATE ASSIGNMENT to SDCCH/4 sub 0 (qemu cell: 2d 06 3f 00 20 02 00 RA T1'T3T2 00 00) */
static void imm_ass(uint8_t ra, uint32_t fn)
{
    if (V.ccch_n >= 4) return;
    uint8_t *b = V.ccch_q[V.ccch_n++];
    uint32_t t1 = (fn / 1326) % 32, t3 = fn % 51, t2 = fn % 26;
    uint16_t st = (uint16_t)(t1 << 11 | t3 << 5 | t2);
    static const uint8_t ia[13] = { 0x2d, 0x06, 0x3f, 0x00, 0x20, 0x02, 0x00, 0, 0, 0, 0x00, 0x00, 0x2b };
    memset(b, 0x2b, 23);
    memcpy(b, ia, sizeof ia);
    b[7] = ra;
    b[8] = (uint8_t)(st >> 8);
    b[9] = (uint8_t)st;
}

/* ---- the DSP side of the interface ---- */
uint32_t vdsp_status(void) { return V.on ? V.status : 0; }

static void put_block(unsigned off, const uint8_t *b)
{
    for (int i = 0; i < 12; i++) W(off + 2 * i) = (uint16_t)(b[2 * i] | (i < 11 ? b[2 * i + 1] << 8 : 0));
}

/* FC_INIT stages */
static void fc_step(void *o)
{
    uintptr_t st = (uintptr_t)o;
    switch (st) {
    case 0: V.status |= 0x18; break;
    case 1:
        W(0xB2) = 2; W(0xB4) = 0x15C4; W(0xB6) = 0x0092; W(0xB8) = 0x041A; W(0xBA) = 0;
        V.status &= ~0x18u;
        break;
    case 2: {
        /* SCH: the cell FN = the L1's own counter, moved to the last SCH frame (FN mod 51 = 1, 11, 21, 31, 41) */
        uint32_t fn = l1_fn(), t3 = fn % 51;
        fn = (fn + HYPER - (t3 == 0 ? 10 : (t3 - 1) % 10)) % HYPER;
        uint32_t t1 = fn / 1326, t2 = fn % 26, t3p = (fn % 51 - 1) / 10;
        uint8_t bsic = 0, o0 = (uint8_t)(bsic << 2 | (t1 >> 9 & 3)), o1 = (uint8_t)(t1 >> 1), o2 = (uint8_t)((t1 & 1) << 7 | t2 << 2 | (t3p >> 1)),
                o3 = (uint8_t)(t3p & 1);
        W(0xC6) = 0xFFF4; W(0xC8) = 0xFFFE; W(0xCA) = 0x041D; W(0xCC) = 0x01B4; W(0xCE) = 0; W(0xD0) = 0; W(0xD2) = 0x0280;
        W(0xD4) = 0x0492; W(0xD6) = 0; W(0xD8) = 1; W(0xDA) = 0; W(0xE0) = 0; W(0xE2) = 0;
        W(0xE4) = (uint16_t)(o0 | o1 << 8); W(0xE6) = (uint16_t)(o2 | o3 << 8);
        V.fn = fn;
        /* (the reference DSP pulses bit 3 for 0.5 ms here; the L1 then reads the result: a reader inside the pulse
         * gets "busy" asserts, so the result is just published) */
        LOGD("vdsp", "SCH: FN %u (T1 %u T2 %u T3' %u), L1 FN %u", fn, t1, t2, t3p, l1_fn());
        break;
    }
    case 3: V.status &= ~0x08u; break;
    }
}

static void rx_step(void *o)
{
    if ((uintptr_t)o == 0) { V.status |= 0x20; return; }
    /* serving-cell level of the block's bursts (reference: 041D, the L1 marks it read with bit 15) */
    static int rx114 = -1;
    if (rx114 < 0) rx114 = getenv("EL71_CELL_RX114") ? (int)strtol(getenv("EL71_CELL_RX114"), NULL, 0) : 0x041D;
    static const char *sweep;
    static uint64_t sweep_t0;
    if (!sweep_t0) { sweep_t0 = host_now_ns(); sweep = getenv("EL71_CELL_RX114_SWEEP"); }
    if (sweep) {     /* test knob: "S:v1,v2,..." = after S s, each value 20 s (finding the bars scale) */
        double t = (host_now_ns() - sweep_t0) / 1e9 - atof(sweep);
        const char *p = strchr(sweep, ':');
        if (p && t >= 0) {
            int idx = (int)(t / 20), i = 0;
            for (p++; *p && i < idx; p++) if (*p == ',') i++;
            if (*p) {
                static int last = -1;
                int v = (int)strtol(p, NULL, 0);
                if (v != last) { LOGI("vdsp", "test: 1114 <- %04x", v); last = v; }
                rx114 = v;
            }
        }
    }
    W(0x114) = (uint16_t)rx114;
    put_block(0x1B6, V.rx_block);
    W(0x1B2) = 0;
    W(0x1B4) = V.rx_status;
    V.status &= ~0x20u;
}

static void cch_rx(const uint16_t *a)
{
    uint8_t *b = V.rx_block;
    uint16_t c1 = a[6], c2 = a[7];      /* 1016 / 1018 */
    V.n_rx++;
    V.rx_status = 0x0010;
    if (c1 == 1 && c2 == 1) bcch_block(b);
    else if (c1 == 2 || c1 == 3) ccch_block(b);
    else {
        unsigned t3 = W(0x06) % 51, mf102 = W(0x04);
        V.rx_status = 0;
        if (t3 >= 2 && t3 <= 5) bcch_block(b);
        else if (t3 >= 22 && t3 <= 25) {
            /* on the SDCCH the L1 reads no CCCH: keep vn_poll (USSD turns, timeouts) at its 3 per 51-multiframe */
            if (t3 == 22 && !ccch_polls) { vn_poll(&net); vn_poll(&net); vn_poll(&net); }
            if (t3 == 22) ccch_polls = 0;
            vn_sdcch_tx(&net, b);
        }
        else if (t3 >= 42 && t3 <= 45 && mf102 < 51) sacch_block(b);
        else if ((t3 >= 6 && t3 <= 9) || (t3 >= 12 && t3 <= 19)) ccch_block(b);
        else { memset(b, 0x2b, 23); V.rx_status = 0x0002; }   /* nothing of ours there: CRC bad */
        if (V.n_rx < 400) LOGD("vdsp", "CCH_RX dedicated FN%%51 %u mf102 %u -> %02x %02x %02x %02x", t3, mf102, b[0], b[1], b[2], b[3]);
    }
    V.status |= 0x20;                    /* busy at once: the L1 polls from the next frame on (reference: +6 ms) */
    htimer_mod_in(V.t_rx[1], 20000000ull);
}

static void cch_tx(void)
{
    uint8_t blk[24];
    V.n_tx++;
    for (int i = 0; i < 12; i++) { uint16_t w = W(0x19A + 2 * i); blk[2 * i] = (uint8_t)w; blk[2 * i + 1] = (uint8_t)(w >> 8); }
    if (V.n_tx < 400) LOGD("vdsp", "CCH_TX %02x %02x %02x %02x %02x %02x", blk[0], blk[1], blk[2], blk[3], blk[4], blk[5]);
    if (!net.active) return;
    if ((blk[0] & 0xF1) != 0x01 || (blk[0] & 0x0C) == 0x04 || (blk[0] & 0x0C) == 0x08) return;   /* SACCH etc. */
    vn_rx(&net, blk);
}

void vdsp_cmd(int16_t c, const uint16_t *args)
{
    if (!V.on) return;
    if (V.tch && (c == 1 || c == 7)) {          /* control channels again: the TCH is over */
        LOGI("vdsp", "TCH/F off (L1 back to control channels)");
        V.tch = false;
        if (net.tch) vn_channel_end_why(&net, 3);
    }
    switch (c) {
    case 1:     /* FC_INIT: FCCH + SCH search */
        V.n_fc++;
        if (V.n_fc < 20) LOGI("vdsp", "FC_INIT #%llu args %04x %04x %04x", (unsigned long long)V.n_fc, args[1], args[2], args[3]);
        V.status |= 0x18;                /* busy at once (reference: +5 ms) */
        htimer_mod_in(V.t_fc[1], 27000000ull);
        htimer_mod_in(V.t_fc[2], 31000000ull);
        htimer_mod_in(V.t_fc[3], 31500000ull);
        break;
    case 7: cch_rx(args); break;
    case 8: cch_tx(); break;
    case 9:     /* TCH_26: the phone is on our TCH/F (after the ASSIGNMENT COMMAND) */
        if (!V.tch && net.active) {
            LOGI("vdsp", "TCH/F on (args %04x %04x %04x %04x %04x)", args[1], args[2], args[3], args[4], args[5]);
            vn_tch_start(&net);
            V.tch = true;
            V.tch_frame = 0;
            W(0x282) = 0; W(0x286) = 3; W(0x2A2) = 3; W(0x238) = 0;
        }
        break;
    default: break;
    }
}

/* TCH/F at block level (reference trace, qemu cell with a call): per 20 ms block the L1 writes its uplink block to
 * 123A..1250 and 1238 = 1 when it is a FACCH frame to send (fill frames have 1238 = 0); downlink FACCH: the DSP puts
 * the block at 1288..129E, 1286 = 0 (good) and 1282 = 1 (valid; 0 = speech only), the L1 writes 1286 = 3 when taken.
 * SACCH/T downlink: 12A4..12BA (L1 header + SI5/SI6), 12A2 = 0 new / 3 taken, every 104 frames. */
static void tch_frame_tick(void)
{
    V.tch_frame++;
    if (V.tch_frame % 4 == 0) {                 /* one TCH block (4 frames, 26-multiframe idle frames ignored) */
        net.tch_ul = net.clk;                   /* the L1 hands over a block every TCH block */
        if (W(0x238) == 1) {
            uint8_t blk[24];
            for (int i = 0; i < 12; i++) { uint16_t w = W(0x23A + 2 * i); blk[2 * i] = (uint8_t)w; blk[2 * i + 1] = (uint8_t)(w >> 8); }
            W(0x238) = 0;
            V.n_facch_ul++;
            if ((blk[0] & 0xF1) == 0x01) vn_rx(&net, blk);
        }
        if (W(0x286) == 3 || W(0x282) == 0) {
            uint8_t b[23];
            if (vn_facch_tx(&net, b)) { put_block(0x288, b); W(0x286) = 0; W(0x282) = 1; V.n_facch_dl++; }
            else W(0x282) = 0;
        }
    }
    if (V.tch_frame % 104 == 52 && W(0x2A2) == 3) {
        uint8_t b[23];
        sacch_block(b);
        put_block(0x2A4, b);
        W(0x2A0) = 0;
        W(0x2A2) = 0;
    }
    if (V.tch_frame % 17 == 0) vn_poll(&net);   /* the CC side runs at VN_HZ (13/s) as on the CCCH */
}

/* every TDMA frame: fresh measurements, RACH */
static void tick(void *o)
{
    static const unsigned meas[] = { 0x180, 0x182, 0x184, 0x188, 0x18A, 0x18C, 0x18E };
    for (unsigned i = 0; i < sizeof meas / sizeof meas[0]; i++)
        if (W(meas[i]) & 0x8000 || W(meas[i]) == 0) { W(meas[i]) = (uint16_t)(V.level + (rand() % 7) - 3); V.n_meas++; }
    if (W(0x190) == 1) {        /* access burst */
        uint8_t ra = (uint8_t)W(0x196);
        uint32_t fn = l1_fn();
        W(0x190) = 0;
        V.n_rach++;
        LOGI("vdsp", "RACH RA %02x at L1 FN %u -> IMMEDIATE ASSIGNMENT SDCCH/4 sub 0", ra, fn);
        vn_channel_start(&net);
        imm_ass(ra, fn);
        imm_ass(ra, (fn + 1) % HYPER);
        imm_ass(ra, (fn + HYPER - 1) % HYPER);
    }
    /* the TCH side steps with the L1's own frame number, not with this host timer: after a host stall the TPU
     * catches up frame by frame while this timer catches up at its own pace, and SACCH/FACCH positions that drift
     * from the L1's made it drop the call ~6 s after any stall >= ~60 ms (radio link timeout) */
    static uint32_t last_fn;
    static bool fn_ok;
    if (V.tch) {
        uint32_t fn = l1_fn(), d = fn_ok ? (fn + HYPER - last_fn) % HYPER : 1;
        if (d > 200) d = 1;                     /* a jump: resync */
        for (uint32_t k = 0; k < d; k++) tch_frame_tick();
        last_fn = fn;
        fn_ok = true;
    } else {
        fn_ok = false;
    }
    {   /* test knob EL71_CELL_POWER=N: RamNet.power (A8EFA574) forced every frame */
        static int pw = -2;
        if (pw == -2) pw = getenv("EL71_CELL_POWER") ? atoi(getenv("EL71_CELL_POWER")) : -1;
        if (pw >= 0) *(volatile uint8_t *)(uintptr_t)0xA8EFA574u = (uint8_t)pw;

    }
    vdsp_bridge_poll();
}

/* measurement word for a Nokia RSSI (dBm): stays inside the L1's accepted AGC window (word >> 2 in 189..285) */
int vdsp_level_for_dbm(int dbm)
{
    int q = 237 + (dbm + 75) * 2;        /* -75 dBm = AGC target; 2 units per dB (guess, tuned by the bars test) */
    if (q < 195) q = 195;
    if (q > 279) q = 279;
    return q * 4;
}

/* ---- SMS between EL71 and the Nokia modem ----
 * MO: vnet.inc puts EL71's SMS-SUBMIT (TPDU) into VnBox mo[] and holds the RP-ACK; a worker thread sends it through
 *     the modem (WMS RAW_SEND, blocking up to 60 s: never on thread F); the result becomes RP-ACK or RP-ERROR (RP cause
 *     from the network, else 41 temporary failure) -> EL71 shows "sent" / "not sent".  Long (concatenated) and UCS2
 *     messages pass through unchanged, one TPDU per segment.
 * MT: SMS-DELIVERs (and STATUS-REPORTs) from the modem are queued here and handed to vnet one at a time (paging,
 *     SAPI 3, CP/RP-DATA); the network gets its ack (WMS SEND_ACK, transfer route) only when EL71 answered: RP-ACK ->
 *     delivered, RP-ERROR / no paging response -> not delivered (RP cause 111), so the SMSC keeps it and retries.
 * loop mode (PC): an MO SMS is "sent" after 1 s and comes back to EL71 from the number it was sent to. */
#include <pthread.h>
#define MTQ_N 16
static struct { uint8_t tpdu[VN_SMS_MAX]; uint8_t len; uint32_t tid; bool ack; } mtq[MTQ_N];
static unsigned mtq_h, mtq_n;
static struct { bool active, ack; uint32_t tid; uint64_t t0; } mt_out;
static struct { volatile bool busy, done; int rc; unsigned cause, mr, len; uint8_t pdu[260]; uint64_t t_loop; } mo;

static void mt_enqueue(const uint8_t *tpdu, unsigned len, uint32_t tid, bool ack)
{
    if (len > VN_SMS_MAX || mtq_n == MTQ_N) {
        LOGW("vdsp", "incoming SMS dropped (%s): not acknowledged, the network will retry", len > VN_SMS_MAX ? "too long" : "queue full");
        if (ack) modem_sms_ack(tid, false, 22);
        return;
    }
    unsigned i = (mtq_h + mtq_n++) % MTQ_N;
    memcpy(mtq[i].tpdu, tpdu, len);
    mtq[i].len = (uint8_t)len;
    mtq[i].tid = tid;
    mtq[i].ack = ack;
    LOGI("vdsp", "incoming SMS (%u bytes, %u queued) for EL71", len, mtq_n);
}

static void *mo_worker(void *arg)
{
    unsigned mr = 0, cause = 0;
    mo.rc = modem_sms_send_ex(mo.pdu, mo.len, &mr, &cause);
    mo.cause = mo.rc == 0 ? 0 : mo.rc == -1 ? 38 : cause;   /* refused locally (no sms permission / not allowed): network out of order */
    mo.mr = mr;
    __atomic_store_n(&mo.done, true, __ATOMIC_RELEASE);
    return NULL;
}

static void sms_poll(VnBox *b, bool modem_up)
{
    uint64_t now = host_now_ns();
    /* MO */
    if (b->mo_seq != b->mo_ack && !mo.busy) {
        mo.pdu[0] = 0;                               /* SMSC: the real SIM's own */
        memcpy(mo.pdu + 1, b->mo, b->mo_len);
        mo.len = 1u + b->mo_len;
        b->mo_ack = b->mo_seq;
        mo.busy = true;
        mo.done = false;
        LOGI("vdsp", "EL71 sends an SMS (%u bytes TPDU)", b->mo_len);
        if (V.loop && !modem_up) {
            mo.t_loop = now + 1000000000ull;
        } else {
            pthread_t th;
            if (pthread_create(&th, NULL, mo_worker, NULL) == 0) pthread_detach(th);
            else { mo.rc = -1; mo.cause = 41; mo.done = true; }
        }
    }
    if (mo.busy && V.loop && !modem_up && mo.t_loop && now >= mo.t_loop) {
        mo.t_loop = 0;
        mo.rc = 0; mo.cause = 0;
        mo.done = true;
        mt_enqueue(mo.pdu + 1, mo.len - 1, 0, false);    /* SUBMIT: vnet turns it into a DELIVER from its DA */
    }
    if (mo.busy && __atomic_load_n(&mo.done, __ATOMIC_ACQUIRE)) {
        mo.busy = false;
        LOGI("vdsp", "SMS from EL71: %s (cause %u) -> %s", mo.rc == 0 ? "sent" : "NOT sent", mo.cause,
             mo.rc == 0 ? "RP-ACK" : "RP-ERROR");
        vn_mo_result(&net, mo.rc == 0, (uint8_t)mo.cause);
    }
    /* MT: one at a time into vnet */
    if (!mt_out.active && mtq_n && b->mt_seq == b->mt_ack && !net.sms_pending) {
        unsigned i = mtq_h;
        mtq_h = (mtq_h + 1) % MTQ_N; mtq_n--;
        memcpy(b->mt, mtq[i].tpdu, mtq[i].len);
        b->mt_len = mtq[i].len;
        b->mt_oa[0] = 0xFF;                          /* SUBMIT -> DELIVER from its DA; DELIVER passed as is */
        b->mt_state = VNB_MT_NONE;
        b->mt_seq++;
        mt_out.active = true;
        mt_out.ack = mtq[i].ack;
        mt_out.tid = mtq[i].tid;
        mt_out.t0 = now;
        LOGI("vdsp", "incoming SMS -> paging EL71");
    }
    if (mt_out.active && b->mt_seq == b->mt_ack && (b->mt_state == VNB_MT_DELIVERED || b->mt_state == VNB_MT_FAILED)) {
        bool ok = b->mt_state == VNB_MT_DELIVERED;
        LOGI("vdsp", "incoming SMS %s EL71 (%.1f s)", ok ? "delivered to" : "NOT delivered to", (now - mt_out.t0) / 1e9);
        if (mt_out.ack) modem_sms_ack(mt_out.tid, ok, 111);
        b->mt_state = VNB_MT_NONE;
        mt_out.active = false;
    }
}

/* ---- USSD between EL71 and the modem ----
 * vnet.inc puts EL71's request / menu answer / cancel into uq; the modem's turns (ME_USSD) go into ua (UCS2 BE),
 * one at a time (a small queue while vnet has not taken the last one).
 * loop mode (PC): a pretend network — "*121#" opens a menu ("1" balance -> final answer, "2" a Cyrillic info text
 * as a second menu, "0" ends), any other code gets a final echo; EL71_CELL_USSD_MT=S: a network-initiated menu
 * S seconds after start. */
#define UAQ_N 4
static struct { uint8_t kind; uint16_t len; uint8_t a[VNB_USSD_A]; } uaq[UAQ_N];
static unsigned uaq_h, uaq_n;
static struct { int step; uint64_t at; uint8_t kind; char text[200]; } uloop;

static void ua_push_utf16(uint8_t kind, const uint16_t *t, unsigned nc)
{
    if (uaq_n == UAQ_N) { LOGW("vdsp", "USSD: queue full, dropped"); return; }
    unsigned i = (uaq_h + uaq_n++) % UAQ_N;
    if (nc > VNB_USSD_A / 2) nc = VNB_USSD_A / 2;
    for (unsigned c = 0; c < nc; c++) { uaq[i].a[2 * c] = (uint8_t)(t[c] >> 8); uaq[i].a[2 * c + 1] = (uint8_t)t[c]; }
    uaq[i].len = (uint16_t)(nc * 2);
    uaq[i].kind = kind;
}

static void ua_push_utf8(uint8_t kind, const char *s)
{
    uint16_t t[182];
    unsigned k = 0;
    for (const unsigned char *p = (const unsigned char *)s; *p && k < 182;) {
        if (*p < 0x80) t[k++] = *p++;
        else if ((*p & 0xE0) == 0xC0 && p[1]) { t[k++] = (uint16_t)((p[0] & 0x1F) << 6 | (p[1] & 0x3F)); p += 2; }
        else if ((*p & 0xF0) == 0xE0 && p[1] && p[2]) { t[k++] = (uint16_t)((p[0] & 0x0F) << 12 | (p[1] & 0x3F) << 6 | (p[2] & 0x3F)); p += 3; }
        else p++;
    }
    ua_push_utf16(kind, t, k);
}

/* the pretend network of loop mode */
static void ussd_loop(uint8_t kind, const char *s)
{
    uint64_t now = host_now_ns();
    uloop.at = now + 1500000000ull;
    if (kind == VNB_UQ_CANCEL) { uloop.step = 0; uloop.at = 0; LOGI("vdsp", "loop USSD: cancelled by EL71"); return; }
    if (kind == VNB_UQ_REQ && !strcmp(s, "*121#")) {
        uloop.step = 1; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "Test menu:\n1 Balance\n2 Info\n0 Exit");
    } else if (kind == VNB_UQ_REQ && !strcmp(s, "*122#")) {    /* a one-frame menu (LAPDm test) */
        uloop.step = 1; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "M");
    } else if (kind == VNB_UQ_REQ) {
        uloop.step = 0; uloop.kind = VNB_UA_FINAL;
        snprintf(uloop.text, sizeof uloop.text, "Request %.40s accepted. Test balance 12.34 UAH, valid to 31.12.2026", s);
    } else if (!strcmp(s, "1")) {
        uloop.step = 0; uloop.kind = VNB_UA_FINAL;
        snprintf(uloop.text, sizeof uloop.text, "Balance: 12.34 UAH");
    } else if (!strcmp(s, "2")) {
        uloop.step = 2; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "Тест: інформація про тариф.\n0 Назад");
    } else if (!strcmp(s, "0") && uloop.step == 2) {
        uloop.step = 1; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "Test menu:\n1 Balance\n2 Info\n0 Exit");
    } else {
        uloop.step = 0; uloop.kind = VNB_UA_END; uloop.text[0] = 0;
    }
    LOGI("vdsp", "loop USSD: %s '%s' -> kind %u in 1.5 s", kind == VNB_UQ_REQ ? "request" : "answer", s, uloop.kind);
}

static void ussd_poll(VnBox *b, bool loop)
{
    if (b->uq_seq != b->uq_ack) {
        char s[VNB_USSD_Q + 1];
        unsigned n = b->uq_len <= VNB_USSD_Q ? b->uq_len : VNB_USSD_Q;
        memcpy(s, b->uq, n);
        s[n] = 0;
        uint8_t kind = b->uq_kind;
        b->uq_ack = b->uq_seq;
        LOGI("vdsp", "EL71 USSD %s (%u characters)", kind == VNB_UQ_REQ ? "request" : kind == VNB_UQ_REPLY ? "menu answer" : "cancel", n);
        if (loop) {
            ussd_loop(kind, s);
        } else {
            int rc = kind == VNB_UQ_REQ ? modem_ussd_orig(s, n) : kind == VNB_UQ_REPLY ? modem_ussd_answer(s, n) : modem_ussd_cancel();
            if (rc && kind != VNB_UQ_CANCEL) {
                static const uint16_t none[1];
                ua_push_utf16(VNB_UA_END, none, 0);        /* not sent: EL71 shows the request failed */
            }
        }
    }
    if (loop) {
        uint64_t now = host_now_ns();
        static uint64_t mt_at;
        if (!mt_at && getenv("EL71_CELL_USSD_MT")) mt_at = now + (uint64_t)atoi(getenv("EL71_CELL_USSD_MT")) * 1000000000ull;
        if (mt_at > 1 && now >= mt_at) {
            mt_at = 1;
            uloop.step = 1;
            LOGI("vdsp", "loop USSD: network-initiated menu");
            ua_push_utf8(VNB_UA_MENU, "Network message:\n1 Balance\n0 Exit");
        }
        if (uloop.at && now >= uloop.at) { uloop.at = 0; ua_push_utf8(uloop.kind, uloop.text); }
    }
    if (uaq_n && b->ua_seq == b->ua_ack) {
        unsigned i = uaq_h;
        uaq_h = (uaq_h + 1) % UAQ_N; uaq_n--;
        memcpy(b->ua, uaq[i].a, uaq[i].len);
        b->ua_len = uaq[i].len;
        b->ua_kind = uaq[i].kind;
        b->ua_seq = (uint8_t)(b->ua_seq + 1);
        LOGI("vdsp", "USSD to EL71: %s, %u characters", uaq[i].kind == VNB_UA_FINAL ? "answer" : uaq[i].kind == VNB_UA_MENU ?
             "menu" : uaq[i].kind == VNB_UA_NOTIFY ? "notification" : "end", uaq[i].len / 2u);
    }
}

/* ---- signal bars ----
 * The idle-screen signal icon comes from the firmware's signal-quality cache A8EA3FF8 (getter A0CE9B04; found with
 * help from notes on an earlier EL71 runner): a "-dBm"-like value, fewer bars the higher it is (65 = 5 bars,
 * 72 = 4, 82 = 3, 92 = 2, >= 98 = 1; 0 = full, which is what the cell's level gave).  The L1/AGC side is left
 * alone (its level must stay in the AGC window, §2.2 of GSM-PORTING.md); the cache is rewritten here every frame
 * from the Nokia modem's bars (1 bar while the modem is not registered). */
static void signal_icon(const modem_status_t *st)
{
    static int knob = -2, last = -1;
    if (knob == -2) knob = getenv("EL71_CELL_SIGQ") ? atoi(getenv("EL71_CELL_SIGQ")) : -1;
    int v = -1;
    if (knob >= 0) v = knob;
    else if (st->up && st->mcc) {
        static const int for_bars[6] = { 100, 100, 92, 82, 72, 65 };
        bool reg = st->reg == MODEM_REG_HOME || st->reg == MODEM_REG_ROAMING;
        int bars = reg ? (st->bars < 0 ? 0 : st->bars > 5 ? 5 : st->bars) : 0;
        v = for_bars[bars];
    }
    if (v < 0) return;
    *(volatile uint32_t *)(uintptr_t)0xA8EA3FF8u = (uint32_t)v;
    if (v != last) { LOGI("vdsp", "signal icon value %d (modem %d dBm, %d bars, reg %d)", v, st->rssi_dbm, st->bars, st->reg); last = v; }
}

/* ---- the modem bridge: VnBox <-> modem.h ---- */
static struct { int state; uint8_t id; bool active; bool alerted, connected; } call;

/* the cell's trace ring (vnet.inc vn_trace: 'U' L3 from EL71, 'D' L3 to it, 'R' RACH, 'A' TCH, 'E' channel end) */
static void trace_drain(void)
{
    static uint8_t r;
    VnBox *b = &net.box;
    if ((uint8_t)(b->tr_w - r) > VNB_TR_N) r = (uint8_t)(b->tr_w - VNB_TR_N);
    while (r != b->tr_w) {
        char hex[64] = "";
        unsigned k = b->tr[r % VNB_TR_N].len;
        for (unsigned i = 0; i < k && i < 14; i++) snprintf(hex + 3 * i, 4, " %02x", b->tr[r % VNB_TR_N].d[i]);
        LOGI("vdsp", "cell %c%s", b->tr[r % VNB_TR_N].kind, hex);
        r++;
    }
}

void vdsp_bridge_poll(void)
{
    VnBox *b = &net.box;
    trace_drain();
    modem_status_t st;
    modem_get_status(&st);
    b->bridge = st.up ? 1 : 0;
    signal_icon(&st);
    if (V.loop && !st.up) {              /* test far end: rings after 2 s, answers after 4 s */
        uint64_t now = host_now_ns();
        b->bridge = 1;
        while (b->up_r != b->up_w) {
            VnbCc e = b->up[b->up_r % VNB_CC_N];
            b->up_r = (uint8_t)(b->up_r + 1);
            LOGI("vdsp", "loop far end: event %u from EL71%s", e.ev, e.ev == VNB_CC_DTMF_START ? " (DTMF start)" :
                 e.ev == VNB_CC_DTMF_STOP ? " (DTMF stop)" : e.ev == VNB_CC_HOLD ? " (hold)" : e.ev == VNB_CC_RETRIEVE ? " (retrieve)" : "");
            if (e.ev == VNB_CC_SETUP) { V.loop_alert = now + 2000000000ull; V.loop_conn = now + 4000000000ull; }
            if (e.ev == VNB_CC_DISC) V.loop_alert = V.loop_conn = 0;
        }
        static uint64_t mt_at;          /* test knob EL71_CELL_MT=S: the far end calls EL71 S seconds after start */
        if (!mt_at && getenv("EL71_CELL_MT")) mt_at = now + (uint64_t)atoi(getenv("EL71_CELL_MT")) * 1000000000ull;
        if (mt_at > 1 && now >= mt_at && (uint8_t)(b->dn_w - b->dn_r) < VNB_CC_N) {
            VnbCc m = { .ev = VNB_CC_SETUP, .len = 10 };
            memcpy(m.num, "0123456789", 10);
            b->dn[b->dn_w % VNB_CC_N] = m; b->dn_w = (uint8_t)(b->dn_w + 1);
            mt_at = 1;
            LOGI("vdsp", "loop far end: calling EL71");
        }
        VnbCc d = { 0 };
        if (V.loop_alert && now >= V.loop_alert) { d.ev = VNB_CC_ALERT; V.loop_alert = 0; }
        else if (V.loop_conn && now >= V.loop_conn) { d.ev = VNB_CC_CONNECT; V.loop_conn = 0; }
        if (d.ev) { b->dn[b->dn_w % VNB_CC_N] = d; b->dn_w = (uint8_t)(b->dn_w + 1); LOGI("vdsp", "loop far end: event %u to EL71", d.ev); }
        if (d.ev == VNB_CC_CONNECT && getenv("EL71_CELL_STALL_MS")) {   /* test knob: a host stall of thread F (phone) */
            long ms = atol(getenv("EL71_CELL_STALL_MS"));
            struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };
            LOGI("vdsp", "test: stalling thread F %ld ms", ms);
            nanosleep(&ts, NULL);
        }
        sms_poll(b, false);
        ussd_poll(b, true);
        return;
    }
    if (st.up && !V.plmn_fixed && st.mcc && st.mcc < 1000 && (st.mcc != V.mcc || st.mnc != V.mnc)) {
        V.mcc = st.mcc; V.mnc = st.mnc; V.mnc_len = st.mnc_len ? st.mnc_len : 2;   /* the cell = the real network */
        LOGI("vdsp", "cell PLMN follows the Nokia's network: %03u-%0*u", V.mcc, V.mnc_len, V.mnc);
    }
    if (st.up && !V.name_fixed && (st.long_name[0] || st.spn[0])) {   /* follows SIM swap / roaming; sent at every LU */
        snprintf(V.name_long, sizeof V.name_long, "%s", st.spn[0] ? st.spn : st.long_name);   /* the Nokia shows the SPN */
        snprintf(V.name_short, sizeof V.name_short, "%s", V.name_long);
    }
    if (0 && st.up && st.rssi_dbm && !getenv("EL71_CELL_LEVEL")) {
        /* DISABLED (2026-12-09): the L1 runs its AGC towards word >> 2 = 237; a constant level away from that target
         * (phone: the modem's -125 dBm "no measurement" -> 195, or 225) makes RR lose the cell again and again (repeated
         * FC_INIT, no CCH_RX: reproduced on the PC).  The measurement stays at the AGC target (0x3B4). */
        /* level word: the L1 accepts a sample only within +-48 of its AGC target 237 (in word >> 2 units, the RF
         * driver's conversion A0B227D6); 0x3B4 = target.  Mapping to EL71 bars: see vdsp_level_for_dbm */
        V.level = vdsp_level_for_dbm(st.rssi_dbm);
    }
    /* cell -> far end */
    while (b->up_r != b->up_w) {
        VnbCc e = b->up[b->up_r % VNB_CC_N];
        b->up_r = (uint8_t)(b->up_r + 1);
        if (e.ev == VNB_CC_SETUP) {
            char num[16];
            unsigned l = e.len < 13 ? e.len : 13;
            memcpy(num, e.num, l); num[l] = 0;
            uint8_t id = 0;
            char m[32];
            LOGI("vdsp", "EL71 dials %s", simcard_mask(num, m, sizeof m));
            if (modem_dial(num, &id) == 0) { call.active = true; call.id = id; call.alerted = call.connected = false; }
            else {
                VnbCc d = { .ev = VNB_CC_DISC, .cause = 34 };   /* no circuit (modem refused or calls not allowed) */
                b->dn[b->dn_w % VNB_CC_N] = d; b->dn_w = (uint8_t)(b->dn_w + 1);
            }
        } else if (e.ev == VNB_CC_HOLD || e.ev == VNB_CC_RETRIEVE) {
            LOGI("vdsp", "EL71 %s the call", e.ev == VNB_CC_HOLD ? "holds" : "retrieves");
            if (call.active && call.connected) modem_hold(e.ev == VNB_CC_HOLD);
        } else if (e.ev == VNB_CC_DTMF_START || e.ev == VNB_CC_DTMF_STOP) {
            static char digit;
            if (e.ev == VNB_CC_DTMF_START) digit = e.num[0];
            LOGI("vdsp", "EL71 DTMF %s", e.ev == VNB_CC_DTMF_START ? "start" : "stop");   /* the digit is not logged */
            if (call.active && call.connected) modem_dtmf(call.id, digit, e.ev == VNB_CC_DTMF_START);
        } else if (e.ev == VNB_CC_DISC) {
            LOGI("vdsp", "EL71 hangs up (cause %u)", e.cause);
            if (call.active) modem_hangup(call.id);
            call.active = false;
        } else if (e.ev == VNB_CC_CONNECT) {
            LOGI("vdsp", "EL71 answers the incoming call");
            if (call.active) modem_answer(call.id);   /* refused by modem.c unless --modem ...,answer */
        }
    }
    /* far end -> cell */
    modem_event_t me;
    while (modem_poll_event(&me)) {
        if (me.kind == ME_CALLS) {
            const modem_call_t *c = NULL;
            for (int i = 0; i < me.ncalls; i++)
                if ((call.active && me.calls[i].id == call.id) || (!call.active && me.calls[i].state == MC_INCOMING)) c = &me.calls[i];
            VnbCc d = { 0 };
            if (!c && call.active) { d.ev = VNB_CC_DISC; d.cause = 16; call.active = false; }
            else if (c && !call.active && c->state == MC_INCOMING) {
                call.active = true; call.id = c->id; call.alerted = call.connected = false;
                d.ev = VNB_CC_SETUP;
                size_t l = strlen(c->number);
                const char *s = c->number;
                if (*s == '+') { s++; l--; }
                d.len = (uint8_t)(l < 12 ? l : 12);
                memcpy(d.num, s, d.len);
            } else if (c && (c->state == MC_ALERTING) && !call.alerted) { d.ev = VNB_CC_ALERT; call.alerted = true; }
            else if (c && c->state == MC_CONVERSATION && !call.connected) { d.ev = VNB_CC_CONNECT; call.connected = true; }
            else if (c && (c->state == MC_END || c->state == MC_DISCONNECTING)) {
                const char *nm = "";
                d.ev = VNB_CC_DISC;
                d.cause = (uint8_t)(c->end_reason ? qmi_end_reason_cause(c->end_reason, &nm) : 16);
                call.active = false;
                LOGI("vdsp", "far end released the call: CC cause %u to EL71", d.cause);
            }
            if (d.ev && (uint8_t)(b->dn_w - b->dn_r) < VNB_CC_N) { b->dn[b->dn_w % VNB_CC_N] = d; b->dn_w = (uint8_t)(b->dn_w + 1); }
        } else if (me.kind == ME_SMS && me.pdu_len > 1) {
            /* transfer route = bare TPDU, RAW_READ = SMSC + TPDU; check the shape to be sure */
            unsigned sl = me.pdu[0] + 1u < me.pdu_len ? me.pdu[0] + 1u : 0;
            if (sms_tpdu_is_deliver(me.pdu, me.pdu_len)) sl = 0;
            else if (sl && sms_tpdu_is_deliver(me.pdu + sl, me.pdu_len - sl)) ;
            else sl = me.sms_smsc ? sl : 0;
            mt_enqueue(me.pdu + sl, me.pdu_len - sl, me.sms_tid, me.sms_ack_needed);
        } else if (me.kind == ME_USSD) {
            ua_push_utf16(me.ussd_kind, me.ussd, me.ussd_len);
        }
    }
    sms_poll(b, st.up);
    ussd_poll(b, false);
}

/* ---- device ---- */
int vdsp_start(uint16_t *shm)
{
    const char *o = cell_opt ? cell_opt : "off";
    if (!strcmp(o, "off")) return 0;
    V.shm = shm;
    char buf[128], *save = NULL;
    snprintf(buf, sizeof buf, "%s", o);
    for (char *t = strtok_r(buf, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
        if (!strncmp(t, "plmn=", 5)) {
            V.mcc = (unsigned)atoi(t + 5) / (strlen(t + 5) == 6 ? 1000 : 100);
            V.mnc = (unsigned)atoi(t + 5 + 3);
            V.mnc_len = strlen(t + 5) == 6 ? 3 : 2;
            V.plmn_fixed = true;
        } else if (!strcmp(t, "loop")) V.loop = true;
        else if (!strncmp(t, "lac=", 4)) V.lac = (unsigned)strtoul(t + 4, NULL, 0);
        else if (!strncmp(t, "ci=", 3)) V.ci = (unsigned)strtoul(t + 3, NULL, 0);
        else if (!strncmp(t, "name=", 5)) { snprintf(V.name_long, sizeof V.name_long, "%s", t + 5); snprintf(V.name_short, sizeof V.name_short, "%s", t + 5); V.name_fixed = true; }
    }
    if (getenv("EL71_CELL_LEVEL")) V.level = (int)strtol(getenv("EL71_CELL_LEVEL"), NULL, 0);   /* test knob */
    V.t_tick = htimer_new("vdsp-tick", tick, NULL);
    for (uintptr_t i = 0; i < 4; i++) V.t_fc[i] = htimer_new("vdsp-fc", fc_step, (void *)i);
    for (uintptr_t i = 0; i < 2; i++) V.t_rx[i] = htimer_new("vdsp-rx", rx_step, (void *)i);
    htimer_periodic(V.t_tick, 4615385ull);
    net.box.magic = VNB_MAGIC;
    V.on = true;
    LOGI("vdsp", "virtual cell on: PLMN %03u-%0*u LAC %u CI %u (block-level fake DSP, stub mode)", V.mcc, V.mnc_len, V.mnc, V.lac, V.ci);
    return 0;
}

/* the modem knows the real network: name the cell after it (before EL71 reads the BCCH) */
void vdsp_set_plmn(unsigned mcc, unsigned mnc, unsigned mnc_len)
{
    V.mcc = mcc; V.mnc = mnc; V.mnc_len = mnc_len;
}

void vdsp_report(void)
{
    if (V.on)
        LOGI("vdsp", "FC_INIT %llu, CCH_RX %llu, CCH_TX %llu, RACH %llu, measurements %llu; LAPDm L3 in %u out %u, calls %u, SMS in %u delivered %u",
             (unsigned long long)V.n_fc, (unsigned long long)V.n_rx, (unsigned long long)V.n_tx, (unsigned long long)V.n_rach,
             (unsigned long long)V.n_meas, net.stats[0], net.stats[1], net.stats[6], net.stats[2], net.stats[3]);
}

/* hle.tsv slot 286: the L1's "next frame action" setter FUN_a0a6fd22 (slot A8EF3F94, idle = A0A718A9), run and
 * cleared by the TPU INT1 handler.  The original SExits when an action is set while the previous one has not run yet;
 * that happens whenever the runner's thread F is held up for a few frames (phone: ElfPack start, ringtone, memtrim,
 * any CPU load) and the frame HISRs then run back to back.  Here the newer action simply replaces the older one (on
 * real hardware this cannot happen: the frame timing is the hardware's).  Same semantics otherwise. */
#include "hle.h"
static void hle_l1_slot_set(cpu_regs_t *r)
{
    volatile uint32_t *slot = (volatile uint32_t *)(uintptr_t)0xA8EF3F94u;
    static unsigned n;
    uint32_t old = *slot;
    static unsigned twice;
    if (old != 0xA0A718A9u && twice++ < 20)
        LOGW("vdsp", "L1 slot set twice (#%u): %08x over %08x (lr %08x) - kept going", twice, r->r[0], old, r->r[14]);
    else if (old == 0xA0A718A9u && n++ < 300) LOGT("vdsp", "L1 slot <- %08x (lr %08x) L1 FN %u", r->r[0], r->r[14], l1_fn());
    *slot = r->r[0];
    extern void tpu_l1_slot_set(void);
    tpu_l1_slot_set();
}
HLE_STUB("l1_slot_set", hle_l1_slot_set, 0);

/* dev/memtrim.c skips its pass during a call (the pass stalls thread F ~50 ms on the phone) */
bool vdsp_in_call(void) { return V.on && (V.tch || net.active); }
