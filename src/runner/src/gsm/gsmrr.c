/* gsm/gsmrr.c — host RR for EL71_GSM=hle (docs/GSM-HLE.md §4): answers MM_Sublayer 4064 at the RR SAP.
 *
 * Camping (2026-12-11, traced against the stock RR on the loop cell):
 *  - MM -> RR 0000 RR_ACT_REQ {0/1, MM's PLMN block A8EA3FC8}.
 *  - the stock RR then fills its serving-cell record A8EFA7E4, read by MM (FUN_a0da758a, FUN_a0ce8f58, FUN_a0da6ef0):
 *      +0 LAI (PLMN BCD 3 bytes + LAC big endian), +A u16 1 (suitable cell), +C 0x1B (cell status, = ACT_IND w0),
 *      +1C 1
 *    and answers RR -> MM 0006 RR_ACT_IND {0x1B, 0, 1} (prio 4).
 *  - MM compares the record's LAI with EF LOCI: equal and "updated" = normal service without a location update.
 *    So at the virtual card's power-on LOCI is set to this cell's LAI (simcard_set_loci): no L3 exchange is needed
 *    to camp.  (Location update / MM connections = next step: RR_EST_REQ 0002, see the doc.)
 *  - The cell's PLMN = the Nokia modem's (as the virtual SIM's home network with imsi=modem), LAC 1.
 * Signal bars: the firmware's signal-quality cache A8EA3FF8 (getter A0CE9B04) from the modem's bars, once a second
 * (mapping of the old virtual cell). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mem.h"
#include "log.h"
#include "modem.h"
#include "simcard.h"
#include "gsmhle.h"
#include "sublcd.h"
#include "netrat.h"

#define MM        0x4064
#define RR        0x4065
#define RR_CELL   0xA8EFA7E4u
#define SIGQ      0xA8EA3FF8u
#define LAC       1

static struct {
    unsigned mcc, mnc, mnc_len;
    bool plmn_set;
    unsigned n_rx, ticks, act;
    int last_bars;
} R = { .mcc = 999, .mnc = 99, .mnc_len = 2, .last_bars = -2 };

static void wr8(uint32_t a, uint8_t v) { if (mem_readable(a, 1)) *(volatile uint8_t *)(uintptr_t)a = v; }
static void wr16(uint32_t a, uint16_t v) { if (mem_readable(a, 2)) *(volatile uint16_t *)(uintptr_t)a = v; }
static void wr32(uint32_t a, uint32_t v) { if (mem_readable(a, 4)) *(volatile uint32_t *)(uintptr_t)a = v; }

static void fill_cell(void);
/* ---- timed actions (run from the OS tick, IRQ context; posting goes through gsmhle's HISR queue) ---- */
enum { A_EST_CNF = 1, A_EST_CNF_PAGE, A_REL_IND, A_ACT_IND, A_PAGE_IND };
static struct act { unsigned at, kind; } Q[16];
static unsigned nq;
static void later(unsigned ms, unsigned kind)
{
    if (nq == 16) { LOGW("gsmrr", "action queue full"); return; }
    Q[nq].at = R.ticks + (ms * 217 + 999) / 1000;
    Q[nq++].kind = kind;
}

/* downlink L3 message to MM / CC / SS the way RR_Sap0 406A delivers it: descriptor A8F3897C
 * {+0 channel AF, +4 seq, +8 frame, +C 0, +10 buffer A8F38880, +14 length, +20 release fn A0DB4FB9} */
#define DL_DESC 0xA8F3897Cu
#define DL_BUF  0xA8F38880u
static void downlink(const uint8_t *l3, unsigned len, uint16_t dst, uint16_t id, unsigned prio, int where, uint32_t other)
{
    static unsigned seq = 5;
    for (unsigned i = 0; i < len; i++) wr8(DL_BUF + i, l3[i]);
    wr32(DL_DESC + 0x00, 0xAF);
    wr32(DL_DESC + 0x04, seq++);
    wr32(DL_DESC + 0x08, R.ticks);
    wr32(DL_DESC + 0x0C, 0);
    wr32(DL_DESC + 0x10, DL_BUF);
    wr32(DL_DESC + 0x14, len);
    wr32(DL_DESC + 0x18, 0);
    wr32(DL_DESC + 0x1C, 0);
    wr32(DL_DESC + 0x20, 0xA0DB4FB9u);
    if (where == 0) gsmhle_send(0x406A, dst, id, prio, DL_DESC, other, 0);   /* desc in word 0 (CC, SS) */
    else gsmhle_send(0x406A, dst, id, prio, other, DL_DESC, 0);               /* desc in word 1 (MM) */
}

/* SAPI 3 (SMS): SMS_L2IF waits for the link establishment from L2 (400A -> 4070: 0066 confirm after its request,
 * 0065 indication when the network starts it) */
#define SMS_DL 0xA8F38900u                                 /* {u32 length, CP message} for CPO/CPT (RR buffer, unused) */
static bool s3_up;
static unsigned n_mt_setup;
static bool ringing;
/* scenario "waitmt" (scn.c): incoming calls presented to EL71 so far */
unsigned gsmrr_mt_setups(void) { return n_mt_setup; }
static void sapi3_up(void)
{
    if (s3_up) return;
    s3_up = true;
    gsmhle_send(0x400A, 0x4070, 0x0065, 0, 0, 0, 0);
}

static void up_assignment_complete(void)
{
    static const uint8_t ac[] = { 0x06, 0x29, 0x00 };
    gsmnet_l3_up(0, ac, sizeof ac);
}

/* CC instance process of a downlink CC message (first octet: TI flag + value, MS view): CC_CALL_Control 4046..4055,
 * transactions EL71 started (flag 1 in our messages) at 4046 + TI, the network's at 4046 + 8 + TI (stock trace:
 * MO call 4046, MT call 404E) */
uint16_t gsmrr_cc_cepid(uint8_t octet0)
{
    unsigned tiv = (octet0 >> 4) & 7, flag = octet0 >> 7;
    return (uint16_t)(0x4046 + tiv + (flag ? 0 : 8));
}

/* one downlink message from the L3 network: route it like RR_Sap0 (by protocol discriminator) */
static void route_dl(const uint8_t *m, unsigned len, unsigned sapi)
{
    char h[3 * 24 + 1], *p = h;
    for (unsigned i = 0; i < len && i < 24; i++) p += sprintf(p, " %02x", m[i]);
    unsigned pd = m[0] & 0x0F;
    LOGI("gsmrr", "D%s%s", sapi ? "3" : "", h);
    if (pd == 0x06) {                                      /* RR: done by the host RR itself */
        if (m[1] == 0x0D) {                                /* CHANNEL RELEASE */
            gsmhle_send(RR, MM, 0x000C, 8, 0x200, 1, 0);
            gsmnet_channel_end();
            s3_up = false;
            if (ringing) { ringing = false; sublcd_ring(0); }
            later(150, A_ACT_IND);
        } else if (m[1] == 0x2E) {                         /* ASSIGNMENT COMMAND (TCH/F speech) */
            gsmnet_tch_start();
            gsmhle_send(RR, MM, 0x000D, 4, 2, 1, 0);       /* RR_SYNC_IND: channel mode speech -> MM -> CC -> MSM */
            up_assignment_complete();
        } else LOGI("gsmrr", "RR message %02x not used", m[1]);
        return;
    }
    if (pd == 0x05) downlink(m, len, MM, 0x0008, 4, 1, 0);
    else if (pd == 0x03) {                                 /* CC: instance by TI (MS view) */
        if (len >= 2 && !(m[0] & 0x80) && (m[1] & 0x3F) == 0x05) {   /* SETUP: an incoming call is presented */
            n_mt_setup++;
            ringing = true;
            sublcd_ring(1);                                /* outer screen on while it rings (flip closed) */
        } else if (ringing && len >= 2 && (m[1] & 0x3F) != 0x05) { /* DISCONNECT / RELEASE: call over, normal timeout */
            unsigned mt = m[1] & 0x3F;
            if (mt == 0x25 || mt == 0x2D || mt == 0x2A) { ringing = false; sublcd_ring(0); }   /* on through the call */
        }
        downlink(m, len, gsmrr_cc_cepid(m[0]), 0x0000, 8, 0, 0);
    } else if (pd == 0x0B) {                               /* SS: stock RR_Sap0 posts {desc, 0x0F} with prio 0 */
        downlink(m, len, 0x4062, 0x0008, 0, 0, 0x0F);
    }
    else if (pd == 0x09) {                                 /* SMS CP layer on SAPI 3: straight to CPO / CPT */
        sapi3_up();                                        /* (SMS_L2IF 4070 normally parses the L2 frame first) */
        wr32(SMS_DL, len);
        for (unsigned i = 0; i < len; i++) wr8(SMS_DL + 4 + i, m[i]);
        bool mo = m[0] & 0x80;                             /* TI flag: our answer to EL71's transaction */
        if (!mo && len >= 2 && m[1] == 0x01) sublcd_sms();   /* CP-DATA from the network: an incoming SMS */
        gsmhle_send(0x4070, mo ? 0x4074 : 0x4071, 0x006C, 0, SMS_DL, mo ? 1 : 0, 0);
    } else LOGW("gsmrr", "downlink PD %u not routed", pd);
}

static void run_actions(void)
{
    for (unsigned i = 0; i < nq;) {
        if ((int)(R.ticks - Q[i].at) < 0) { i++; continue; }
        unsigned kind = Q[i].kind;
        memmove(&Q[i], &Q[i + 1], (--nq - i) * sizeof Q[0]);
        switch (kind) {
        case A_EST_CNF: gsmhle_send(RR, MM, 0x000A, 4, 0, 0, 0); break;
        case A_EST_CNF_PAGE: gsmhle_send(RR, MM, 0x000B, 4, 0, 0, 0); break;
        case A_REL_IND: gsmhle_send(RR, MM, 0x000C, 8, 0x200, 1, 0); gsmnet_channel_end(); break;
        case A_ACT_IND: fill_cell(); gsmhle_send(RR, MM, 0x0006, 4, 0x1B, 0, 1); break;
        case A_PAGE_IND: gsmhle_send(0x406A, MM, 0x000D, 4, 4, 1, 0); break;
        }
        return;
    }
}

static void dump(const char *tag, uint32_t a, unsigned n)
{
    char hex[3 * 64 + 1], *p = hex;
    if (!a || !mem_readable(a, n)) return;
    for (unsigned i = 0; i < n && i < 64; i++) p += sprintf(p, "%02x%s", *(volatile uint8_t *)(uintptr_t)(a + i), (i & 3) == 3 ? " " : "");
    LOGD("gsmrr", "%s %08x: %s", tag, a, hex);
}

/* GSM 04.08 LAI: MCC/MNC BCD + LAC */
void gsmrr_lai(uint8_t lai[5])
{
    unsigned c1 = R.mcc / 100, c2 = R.mcc / 10 % 10, c3 = R.mcc % 10;
    unsigned n1, n2, n3;
    if (R.mnc_len == 3) { n1 = R.mnc / 100; n2 = R.mnc / 10 % 10; n3 = R.mnc % 10; }
    else { n1 = R.mnc / 10; n2 = R.mnc % 10; n3 = 0xF; }
    lai[0] = (uint8_t)(c2 << 4 | c1);
    lai[1] = (uint8_t)(n3 << 4 | c3);
    lai[2] = (uint8_t)(n2 << 4 | n1);
    lai[3] = (uint8_t)(LAC >> 8);
    lai[4] = (uint8_t)LAC;
}

/* the virtual card is powered on (dev/simdd.c, before the firmware reads it) */
void gsmrr_sim_power_on(void)
{
    modem_status_t st;
    modem_get_status(&st);
    if (st.up && st.mcc && st.mcc < 1000) { R.mcc = st.mcc; R.mnc = st.mnc; R.mnc_len = st.mnc_len ? st.mnc_len : 2; }
    else {
        const char *e = getenv("EL71_GSM_PLMN");          /* PC tests: MCCMNC (default 99999 = the card's default IMSI) */
        if (e && strlen(e) >= 5) {
            R.mcc = (unsigned)(atoi(e) / (strlen(e) == 6 ? 1000 : 100));
            R.mnc_len = strlen(e) == 6 ? 3 : 2;
            R.mnc = (unsigned)atoi(e + 3);
        }
    }
    R.plmn_set = true;
    uint8_t lai[5];
    gsmrr_lai(lai);
    simcard_set_loci(lai, 0xFFFFFFFFu);                  /* no TMSI: MM identifies with the IMSI (vnet pages by IMSI) */
    gsmnet_init(R.mcc, R.mnc, R.mnc_len);
    LOGI("gsmrr", "cell %03u-%0*u LAC %u: virtual SIM LOCI set (updated, no location update needed)", R.mcc,
         (int)R.mnc_len, R.mnc, LAC);
}

static void fill_cell(void)
{
    uint8_t lai[5];
    gsmrr_lai(lai);
    for (int i = 0; i < 5; i++) wr8(RR_CELL + i, lai[i]);
    wr16(RR_CELL + 0x0A, 1);
    wr8(RR_CELL + 0x0C, 0x1B);
    wr8(RR_CELL + 0x1C, 1);
}

void gsmrr_rx(unsigned src, unsigned dst, unsigned id, unsigned len, const uint32_t w[3])
{
    R.n_rx++;
    if (R.n_rx < 200) LOGI("gsmrr", "taken %04x>%04x msg %04x len %u {%08x %08x %08x}", src, dst, id, len, w[0], w[1], w[2]);
    for (int k = 1; k < 3; k++) if (w[k] >= 0xA8000000u && w[k] < 0xAE000000u) dump("  *", w[k], 48);
    if (src == MM && dst == RR && id == 0x0000) {            /* RR_ACT_REQ {0/1, plmn block} */
        fill_cell();
        gsmhle_send(RR, MM, 0x0006, 4, 0x1B, 0, 1);           /* RR_ACT_IND as the stock RR sends it after camping */
        if (R.act++ < 8) LOGI("gsmrr", "RR_ACT_REQ (%u) -> camped on %03u-%0*u LAC %u", w[0], R.mcc, (int)R.mnc_len, R.mnc, LAC);
    } else if (src == MM && dst == RR && id == 0x0002) {     /* RR_EST_REQ {cause, {len, initial L3} or 0} */
        uint8_t l3[64]; unsigned n = 0;
        if (w[1] && mem_readable(w[1], 64)) {
            n = *(volatile uint8_t *)(uintptr_t)w[1];
            if (n > sizeof l3) n = sizeof l3;
            for (unsigned i = 0; i < n; i++) l3[i] = *(volatile uint8_t *)(uintptr_t)(w[1] + 1 + i);
        }
        LOGI("gsmrr", "RR_EST_REQ cause %u, initial message %u bytes", w[0], n);
        gsmnet_channel_start();
        wr32(0xA8F370E4u, 1);      /* SMS_L2IF: SAPI 3 may be set up on this channel (1 in the stock run, set by L2) */
        if (w[0] == 2 && !n) {                              /* answer to paging: RR builds the PAGING RESPONSE */
            uint8_t pr[20] = { 0x06, 0x27, 0x07, 0x03, 0x53, 0x19, 0x84 };
            unsigned k = 7;
            uint8_t mi[9];
            if (gsmnet_mi(mi)) { memcpy(pr + k, mi, 1 + mi[0]); k += 1 + mi[0]; }
            gsmhle_send(RR, MM, 0x000B, 4, 0, 0, 0);       /* EST_CNF (paging) before any downlink */
            gsmnet_l3_up(0, pr, k);
        } else {
            gsmhle_send(RR, MM, 0x000A, 4, 0, 0, 0);       /* RR_EST_CNF before any downlink */
            if (n) gsmnet_l3_up(0, l3, n);
        }
    } else if (dst == RR || dst == 0x406A) {
        if (R.n_rx < 200) LOGI("gsmrr", "  (not handled)");
    }
}

/* EL71 sends an L3 message on the established connection (L2 request hook, kind 3/4 = data) */
void gsmrr_uplink(unsigned kind, unsigned sapi, const uint8_t *m, unsigned len)
{
    gsmnet_l3_up(sapi ? 3 : 0, m, len);
}

/* other L2 requests (gsmhle.c): kind 1 = establish (SAPI 3 for SMS) */
void gsmrr_l2_other(unsigned kind, unsigned sapi)
{
    LOGI("gsmrr", "L2 request kind %u sapi %u", kind, sapi);
    if (kind == 1 && sapi) {
        s3_up = true;
        gsmhle_send(0x400A, 0x4070, 0x0066, 0, 0, 0, 0);   /* DL_EST_CNF on SAPI 3 */
    }
}

void gsmrr_observe(uint32_t m, unsigned src, unsigned dst)
{
    if (src == MM && (dst >> 8) == 0x42)
        LOGD("gsmrr", "MM -> MMI %04x msg %04x", dst, *(volatile uint16_t *)(uintptr_t)(m + 0x10));
}

/* OS tick (IRQ context, 216/s) */
void gsmrr_tick(void)
{
    ++R.ticks;
    if (nq) run_actions();
    if (R.ticks % 17 == 0) {                               /* ~13/s: the L3 network and the modem bridge */
        gsmnet_poll();
        if (gsmnet_paging()) { later(50, A_PAGE_IND); LOGI("gsmrr", "paging EL71"); }
    }
    if (R.ticks % 4 == 0) {                                /* downlink, one message per 18 ms (one descriptor) */
        uint8_t m[256]; unsigned len, sapi;
        if (gsmnet_take_dl(m, &len, &sapi)) route_dl(m, len, sapi);
    }
    if (R.ticks % 217) return;
    netrat_tick();                                         /* status-bar data type (G/E/3G/4G), src/gsm/netrat.c */
    modem_status_t st;
    modem_get_status(&st);
    static gsmrr_sig_t sig;
    int b = gsmrr_sig_step(&sig, st.up, st.reg == MODEM_REG_HOME || st.reg == MODEM_REG_ROAMING, st.rssi_dbm, st.bars);
    static const uint8_t q[6] = { 100, 100, 92, 82, 72, 65 };   /* bars -> signal-quality value (65 = 5 bars .. >= 98 = 1) */
    wr32(SIGQ, q[b < 0 ? 0 : b > 5 ? 5 : b]);
    if (b != R.last_bars) { LOGI("gsmrr", "signal: %d bars (modem %d dBm, %d bars, reg %d)", b, st.rssi_dbm, st.bars, st.reg); R.last_bars = b; }
}

/* Signal bars shown by EL71, once a second from the modem's state, made steady like a real phone's:
 *  - readings without a measurement (0 / <= -120 dBm: LTE often reports none, and LTE<->GSM changes / CS fallback)
 *    are ignored while the modem is registered; the last good level stays (modem.c asks NAS GET_SIG_INFO for
 *    the per-RAT level, LTE RSRP, when GET_SIGNAL_STRENGTH has none);
 *  - a new level must hold for 3 updates before the display moves, and it moves by one bar per update;
 *  - not registered for 10 s in a row: 0 bars (EL71 shows one bar, its lowest).
 * No modem (PC): 5 bars. */
int gsmrr_sig_step(gsmrr_sig_t *s, bool up, bool reg, int dbm, int bars)
{
    if (!s->init) { s->init = true; s->shown = up ? -1 : 5; s->cand = -1; }
    if (!up) { s->shown = 5; return 5; }
    if (bars < 0) bars = 0;
    if (bars > 5) bars = 5;
    int target;
    if (!reg) {
        if (++s->unreg < 10) return s->shown < 0 ? 0 : s->shown;
        target = 0;
    } else {
        s->unreg = 0;
        if (dbm == 0 || dbm <= -120) return s->shown < 0 ? 0 : s->shown;   /* no measurement: keep the last good */
        target = bars;
    }
    if (s->shown < 0) { s->shown = target; s->cand = -1; return s->shown; }
    if (target == s->shown) { s->cand = -1; s->held = 0; return s->shown; }
    if (target != s->cand) { s->cand = target; s->held = 1; return s->shown; }
    if (++s->held >= 3) s->shown += target > s->shown ? 1 : -1;   /* held: step one bar towards it */
    return s->shown;
}
