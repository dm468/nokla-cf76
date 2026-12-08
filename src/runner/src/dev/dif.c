/* dev/dif.c — DIF v2 display interface F7100000 (M1-T8, lcd.h).  Thin port of pmb887x-emu dif_v2.c (GPL-2.0):
 * only the 8-bit parallel (8080) mode the EL71 uses, synchronous:
 *  - TXD (F7108000..BFFF) word -> bus bytes at once.  Per FIFO word: CSREG snapshot; BSCONF n (parallel 9-bit
 *    modes count as 1); n != 0: bit mux (BMREG/BCSEL/BCREG/INVERT_BIT; CSREG.CD bypasses the mux) then
 *    lanes (4/TXFA) x n bytes from the low end; n == 0: 4/TXFA bytes, each muxed.  CD pin = CSREG.CD ^ !CDPOL,
 *    CS1 must be asserted (CS1POL) or the bytes are dropped (logged).  Bytes go to the JBT6K71 (jbt_bus_write).
 *  - TPS_CTRL = packet length in bus words; the DMAC (request 4, flow controller = DIF) pulls exactly that many
 *    FIFO words, then the packet ends (DMAC TC).  TXD writes outside a packet are "direct" writes.
 *  - STARTLCDRD (STARTREAD + READBYTES) arms a read; it runs as soon as the DIF is running (the firmware writes it
 *    with RUNCTRL=0 and then sets RUN).  Bytes are packed into RX FIFO words per RXFA, read from RXD.
 *  - STAT.BSY is never set (nothing is ever in flight).  DIF IRQs 134..137 are not raised (the firmware does not
 *    register them; transfer end is the DMAC TC IRQ) — RIS/MIS still read back sensible values.
 * GRACMD colour conversion per pmb887x-emu dif_convert_color (the EL71 firmware never enables it).
 * YCbCr pixel tag (2026-12-08): in the 24-bit pixel mode (BSCONF 3x8, camera viewfinder / video recording / still
 * preview / video player) the firmware's merge code writes every pixel of a YUV client as 0x8D|Y|Cb|Cr
 * (A060C6C4, A0806B48, A0616038...) and every RGB565 UI pixel as 0x8C|R|G|B (A0616038, A0617948).  The CIF output
 * of the viewfinder and the still is YCbCr (the JPEG encoder and the factory test A0603E98 take it as such), and
 * no software or DIF matrix (COEFF regs, GRACMD) converts it, so the tagged words are converted on the way out:
 * 0x8D -> RGB with BT.601 (studio range, like the video decoder output).  Where exactly the real EL71 does it
 * (DIF word tag, panel) is not known; the tag is the firmware's own per-pixel marker.
 * Not modelled (logged once): serial mode, MRPS_CTRL, PBC pixel-pair conversion. */
#include <string.h>
#include <stdlib.h>
#include "dev.h"
#include "lcd.h"
#include "log.h"
#include "decode.h"
#include "pmb_mod.h"
#include "cpu_regs.h"

#define RXQ 64
#define TXQ 16

static struct {
    pmod_clc_t clc;
    uint32_t runctrl, con, perreg, csreg, lcdtim[2], startlcdrd, coeff[4], pbccon, bmreg[6], bcsel[2], bcreg,
             invert, sync_cfg, sync_cnt, br, fdiv, debug, rxfifo_cfg, mrps, txfifo_cfg, tps;
    uint32_t imsc, isr, err_imsc, err_ris, dmae;
    bool rd_pending;
    bool in_packet, packet_done;
    uint32_t tx_rem;
    uint32_t rx[RXQ];
    int rx_head, rx_n;
    uint32_t rx_packet;
    uint32_t txq_v[TXQ], txq_cs[TXQ];
    int txq_n;
    uint64_t tx_words, tx_bytes, rx_bytes, dropped;
} d;

static bool running(void)
{
    return pmod_clc_enabled(&d.clc) && pmod_clc_rmc(&d.clc) && (d.runctrl & DIFv2_RUNCTRL_RUN);
}
static unsigned tx_align(void) { unsigned a = 1u << ((d.txfifo_cfg & DIFv2_TXFIFO_CFG_TXFA) >> DIFv2_TXFIFO_CFG_TXFA_SHIFT); return a > 4 ? 4 : a; }
static unsigned rx_align(void) { unsigned a = 1u << ((d.rxfifo_cfg & DIFv2_RXFIFO_CFG_RXFA) >> DIFv2_RXFIFO_CFG_RXFA_SHIFT); return a > 4 ? 4 : a; }
static bool parallel(void) { return (d.perreg & DIFv2_PERREG_DIFPERMODE) == DIFv2_PERREG_DIFPERMODE_PARALLEL; }

static unsigned bsconf_n(uint32_t cs, bool *nine)
{
    unsigned b = cs & DIFv2_CSREG_BSCONF;
    *nine = b == DIFv2_CSREG_BSCONF_1x9BIT || b == DIFv2_CSREG_BSCONF_2x9BIT || b == DIFv2_CSREG_BSCONF_3x9BIT;
    switch (b) {
    case DIFv2_CSREG_BSCONF_OFF: return 0;
    case DIFv2_CSREG_BSCONF_1x8BIT: case DIFv2_CSREG_BSCONF_1x9BIT: return 1;
    case DIFv2_CSREG_BSCONF_2x8BIT: case DIFv2_CSREG_BSCONF_2x9BIT: return 2;
    case DIFv2_CSREG_BSCONF_3x8BIT: case DIFv2_CSREG_BSCONF_3x9BIT: return 3;
    default: return 4;
    }
}

/* The bit mux: every output bit is one input bit (BCSEL 0, via BMREG; CSREG.CD bypasses BMREG), a constant
 * (BCSEL 1: BCREG; 2/3: 0), XOR INVERT_BIT.  Frames push ~150-230 K bytes each through it (Java/MMI ~25 fps), so it
 * is precomputed as byte tables: out = (T[CD][0][b0] | T[1][b1] | T[2][b2] | T[3][b3]) ^ const.  The firmware
 * rewrites BMREG/BCSEL around its transfers (tens of thousands of times a minute), so the tables of the last few
 * register sets are cached (one build = 2 x 32 x 256 steps). */
bool dif_px_fast = true;          /* tests: false = always the byte path (reference for the fast path) */
static uint64_t st_fast_words;   /* DMA words that took the RGB565 pixel fast path (p_tx_push_n) */

#define MUXC 4
static struct mux_cfg {
    uint32_t key[10];
    bool valid, identity;
    bool swap16[2];   /* per CD level: out = bytes swapped within each 16-bit half (RGB565 pixel mode) */
    uint32_t c, tab[2][4][256];
} mux_cache[MUXC];
static struct mux_cfg *mux_cur;
static unsigned mux_victim;

static void build_mux(struct mux_cfg *m)
{
    uint8_t mux[32], bcs[32], bcr[32], inv[32];
    m->identity = true;
    for (unsigned i = 0; i < 32; i++) {
        unsigned r = i / 6, sh = (i % 6) * 5;
        if (sh >= 15) sh++;
        mux[i] = (d.bmreg[r] >> sh) & 0x1F;
        bcs[i] = (d.bcsel[i / 16] >> ((i % 16) * 2)) & 3;
        bcr[i] = (d.bcreg >> i) & 1;
        inv[i] = (d.invert >> i) & 1;
        if (mux[i] != i || bcs[i] || inv[i]) m->identity = false;
    }
    memset(m->tab, 0, sizeof m->tab);
    m->c = 0;
    for (unsigned i = 0; i < 32; i++) {
        if (bcs[i] == 1 && bcr[i]) m->c |= 1u << i;
        m->c ^= (uint32_t)inv[i] << i;
        if (bcs[i] != 0) continue;
        for (unsigned cd = 0; cd < 2; cd++) {
            unsigned src = cd ? i : mux[i];
            for (unsigned v = 0; v < 256; v++)
                if (v >> (src & 7) & 1) m->tab[cd][src >> 3][v] |= 1u << i;
        }
    }
    /* the tables are OR-linear in the input bits: checking every single input bit is exact */
    for (unsigned cd = 0; cd < 2; cd++) {
        bool sw = m->c == 0;
        for (unsigned k = 0; k < 4 && sw; k++)
            for (unsigned bit = 0; bit < 8 && sw; bit++)
                if (m->tab[cd][k][1u << bit] != 1u << (8 * (k ^ 1) + bit)) sw = false;
        m->swap16[cd] = sw;
    }
}

static struct mux_cfg *mux_resolve(void)
{
    uint32_t key[10] = { d.bmreg[0], d.bmreg[1], d.bmreg[2], d.bmreg[3], d.bmreg[4], d.bmreg[5], d.bcsel[0], d.bcsel[1],
                         d.bcreg, d.invert };
    for (unsigned k = 0; k < MUXC; k++)
        if (mux_cache[k].valid && !memcmp(mux_cache[k].key, key, sizeof key)) return mux_cur = &mux_cache[k];
    struct mux_cfg *m = &mux_cache[mux_victim++ % MUXC];
    memcpy(m->key, key, sizeof key);
    m->valid = true;
    build_mux(m);
    return mux_cur = m;
}

/* register write: resolved at the next use (the firmware writes the 10 registers one by one: no tables for the
 * half-written sets) */
static void update_mux(void) { mux_cur = NULL; }

static inline uint32_t do_mux(uint32_t v, uint32_t cs)
{
    const struct mux_cfg *m = mux_cur ? mux_cur : mux_resolve();
    if (m->identity) return v;
    const uint32_t (*t)[256] = m->tab[(cs & DIFv2_CSREG_CD) != 0];
    return (t[0][v & 0xFF] | t[1][(v >> 8) & 0xFF] | t[2][(v >> 16) & 0xFF] | t[3][v >> 24]) ^ m->c;
}

/* pin levels -> panel */
static bool cs1_active(uint32_t cs)
{
    bool v = (cs & DIFv2_CSREG_CS1) != 0, pol = (d.perreg & DIFv2_PERREG_CS1POL) != 0;
    bool level = pol ? v : !v;
    return level == 0;   /* panel CS active low */
}
static bool cd_cmd(uint32_t cs)
{
    bool v = (cs & DIFv2_CSREG_CD) != 0, pol = (d.perreg & DIFv2_PERREG_CDPOL) != 0;
    bool level = pol ? v : !v;
    return level == 0;   /* JBT6K71: CD low = index/command */
}

static void bus_send(uint8_t b, uint32_t cs)
{
    d.tx_bytes++;
    if (!cs1_active(cs)) {
        d.dropped++;
        if (log_once(0x4449460000000001ull)) LOGW("lcd", "dif: byte %02x with CS1 inactive (csreg %02x perreg %02x) dropped",
                                                   b, cs, d.perreg);
        return;
    }
    jbt_bus_write(cd_cmd(cs), b);
}

/* GRACMD colour conversion (port of pmb887x-emu dif_convert_color): out[row] = clamp(sum coeff[row][col] *
 * (in[col] - offset[col]) >> 7), 10-bit signed fields; used by the camera viewfinder (YUV -> RGB) */
static uint32_t gra_convert(uint32_t v)
{
    int in[3] = { v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF };
    uint32_t out = v & 0xFF000000u;
    for (int row = 0; row < 3; row++) {
        int r = 0;
        for (int c = 0; c < 3; c++) {
            int co = (int32_t)(d.coeff[row] << (22 - c * 10)) >> 22, of = (int32_t)(d.coeff[3] << (22 - c * 10)) >> 22;
            r += co * (in[c] - of);
        }
        r >>= 7;
        out |= (uint32_t)(r < 0 ? 0 : r > 255 ? 255 : r) << (row * 8);
    }
    return out;
}

/* 0x8D|Y|Cb|Cr -> 0x8C|R|G|B (BT.601 studio range, Q8); other words unchanged.  Only for 3-byte pixel modes. */
static uint64_t dif_yuv_words;
static inline uint32_t yuv_tag(uint32_t v)
{
    if ((v >> 24) != 0x8D) return v;
    int y = (int)((v >> 16) & 0xFF) - 16, cb = (int)((v >> 8) & 0xFF) - 128, cr = (int)(v & 0xFF) - 128;
    int yy = 298 * y + 128;
    int r = (yy + 409 * cr) >> 8, g = (yy - 100 * cb - 208 * cr) >> 8, b = (yy + 516 * cb) >> 8;
    r = r < 0 ? 0 : r > 255 ? 255 : r; g = g < 0 ? 0 : g > 255 ? 255 : g; b = b < 0 ? 0 : b > 255 ? 255 : b;
    dif_yuv_words++;
    return 0x8C000000u | (uint32_t)r << 16 | (uint32_t)g << 8 | (uint32_t)b;
}

static void tx_word(uint32_t v, uint32_t cs)
{
    d.tx_words++;
    if (!parallel() && log_once(0x4449460000000002ull)) LOGW("lcd", "dif: serial mode not modelled (perreg %08x)", d.perreg);
    if (d.pbccon & DIFv2_PBCCON_PBBCONV_MODE && log_once(0x4449460000000003ull)) LOGW("lcd", "dif: PBC mode not modelled");
    if (cs & DIFv2_CSREG_GRACMD && log_once(0x4449460000000004ull))
        LOGI("lcd", "dif: GRACMD colour conversion on (coeff %08x %08x %08x off %08x)", d.coeff[0], d.coeff[1], d.coeff[2], d.coeff[3]);
    unsigned align = tx_align(), per = 4 / align;
    bool nine;
    unsigned n = bsconf_n(cs, &nine);
    if (nine) n = 1;   /* parallel 9-bit modes: one bus word per FIFO slot */
    unsigned words = d.in_packet ? (d.tx_rem < per ? d.tx_rem : per) : 0;
    if (words == 0) words = per;
    if (d.in_packet) {
        d.tx_rem -= d.tx_rem < per ? d.tx_rem : per;
        if (d.tx_rem == 0) { d.in_packet = false; d.packet_done = true; }
    }
    if (n == 3 && !nine && align == 4) v = yuv_tag(v);
    if (n && (cs & DIFv2_CSREG_GRACMD)) {   /* per-lane matrix (not used by the EL71 firmware), then mux */
        for (unsigned lane = 0; lane < per; lane++) {
            uint32_t lv = align == 4 ? v : (v >> (lane * align * 8)) & ((1u << (align * 8)) - 1);
            lv = do_mux(gra_convert(lv), cs);
            for (unsigned i = 0; i < n; i++) bus_send((uint8_t)(lv >> (8 * i)), cs);
        }
    } else if (n) {
        v = do_mux(v, cs);
        if (!cs1_active(cs)) {   /* dropped (logged once by bus_send) */
            for (unsigned lane = 0; lane < per; lane++)
                for (unsigned i = 0; i < n; i++) bus_send((uint8_t)(v >> (8 * (lane * align + i))), cs);
            return;
        }
        uint8_t b[16];   /* per <= 4 lanes x n <= 4 bytes: one CD level for the whole word -> one call */
        unsigned k = 0;
        for (unsigned lane = 0; lane < per; lane++)
            for (unsigned i = 0; i < n; i++) b[k++] = (uint8_t)(v >> (8 * (lane * align + i)));
        d.tx_bytes += k;
        jbt_bus_write_n(cd_cmd(cs), b, k);
    } else {
        for (unsigned i = 0; i < words; i++) bus_send((uint8_t)do_mux((v >> (8 * i * align)) & 0xFF, cs), cs);
    }
}

static void rx_push(uint32_t w)
{
    if (d.rx_n == RXQ) { d.err_ris |= DIFv2_ERRIRQSS_RXFOFL; LOGW("lcd", "dif: RX FIFO overflow"); return; }
    d.rx[(d.rx_head + d.rx_n++) % RXQ] = w;
}

static void do_read(void)
{
    d.rd_pending = false;
    uint32_t n = ((d.startlcdrd & DIFv2_STARTLCDRD_READBYTES) >> DIFv2_STARTLCDRD_READBYTES_SHIFT) + 1;
    unsigned align = rx_align(), per = 4 / align;
    uint32_t acc = 0;
    unsigned k = 0;
    bool cmd = cd_cmd(d.csreg), sel = cs1_active(d.csreg);
    jbt_bus_read_begin();
    for (uint32_t i = 0; i < n; i++) {
        uint8_t b = sel ? jbt_bus_read(cmd) : 0;
        d.rx_bytes++;
        acc |= (uint32_t)b << (k * align * 8);
        if (++k == per) { rx_push(acc); acc = 0; k = 0; }
    }
    if (k) rx_push(acc);
    d.rx_packet = n;
    LOGT("lcd", "dif: read %u bytes (csreg %02x rxfifo_cfg %08x) pc=%08x", n, d.csreg, d.rxfifo_cfg, bus_cur_pc);
    dmac_kick();
}

static void drain(void)
{
    if (!running()) return;
    for (int i = 0; i < d.txq_n; i++) tx_word(d.txq_v[i], d.txq_cs[i]);
    d.txq_n = 0;
    if (d.tps && !d.in_packet) {
        d.tx_rem = d.tps;
        d.tps = 0;
        d.in_packet = true;
        d.packet_done = false;
        LOGT("lcd", "dif: TX packet %u words", d.tx_rem);
    }
    if (d.rd_pending) do_read();
    dmac_kick();
}

static void txd_write(uint32_t v)
{
    if (!running()) {
        if (d.txq_n == TXQ) { d.err_ris |= DIFv2_ERRIRQSS_TXFOFL; LOGW("lcd", "dif: TX FIFO overflow (stopped)"); return; }
        d.txq_v[d.txq_n] = v;
        d.txq_cs[d.txq_n++] = d.csreg;
        return;
    }
    tx_word(v, d.csreg);
    if (d.packet_done) dmac_kick();
}

static uint32_t ris(void)
{
    uint32_t r = d.isr;
    if (d.rx_n) r |= DIFv2_RIS_RXSREQ;
    if (d.err_ris & d.err_imsc) r |= DIFv2_RIS_ERR;
    return r;
}

static uint32_t dif_read(void *o, uint32_t off, unsigned size)
{
    uint32_t v = 0, a = off & ~3u;
    if (a >= DIFv2_TXD && a < DIFv2_RXD) return 0;
    if (a >= DIFv2_RXD) {
        if (!d.rx_n) {
            d.err_ris |= DIFv2_ERRIRQSS_RXFUFL;
            if (log_once(((uint64_t)0x44494652 << 32) | bus_cur_pc)) LOGW("lcd", "dif: RXD read with empty FIFO pc=%08x", bus_cur_pc);
            return 0;
        }
        v = d.rx[d.rx_head];
        d.rx_head = (d.rx_head + 1) % RXQ;
        d.rx_n--;
        LOGT("lcd", "dif: RXD -> %08x pc=%08x", v, bus_cur_pc);
        return v;
    }
    switch (a) {
    case DIFv2_CLC: v = pmod_clc_get(&d.clc); break;
    case DIFv2_ID: v = 0xF043C012; break;
    case DIFv2_RUNCTRL: v = d.runctrl; break;
    case DIFv2_CON: v = d.con; break;
    case DIFv2_PERREG: v = d.perreg; break;
    case DIFv2_CSREG: v = d.csreg; break;
    case DIFv2_LCDTIM1: case DIFv2_LCDTIM2: v = d.lcdtim[(a - DIFv2_LCDTIM1) / 4]; break;
    case DIFv2_STARTLCDRD: v = d.startlcdrd; break;
    case DIFv2_STAT: v = 0; break;
    case DIFv2_COEFF_REG1: case DIFv2_COEFF_REG2: case DIFv2_COEFF_REG3: case DIFv2_OFFSET:
        v = d.coeff[(a - DIFv2_COEFF_REG1) / 4]; break;
    case DIFv2_PBCCON: v = d.pbccon; break;
    case DIFv2_BMREG0: case DIFv2_BMREG1: case DIFv2_BMREG2: case DIFv2_BMREG3: case DIFv2_BMREG4: case DIFv2_BMREG5:
        v = d.bmreg[(a - DIFv2_BMREG0) / 4]; break;
    case DIFv2_BCSEL0: case DIFv2_BCSEL1: v = d.bcsel[(a - DIFv2_BCSEL0) / 4]; break;
    case DIFv2_BCREG: v = d.bcreg; break;
    case DIFv2_INVERT_BIT: v = d.invert; break;
    case DIFv2_SYNC_CONFIG: v = d.sync_cfg; break;
    case DIFv2_SYNC_COUNT: v = d.sync_cnt; break;
    case DIFv2_BR: v = d.br; break;
    case DIFv2_FDIV: v = d.fdiv; break;
    case DIFv2_DEBUG: v = d.debug; break;
    case DIFv2_RXFIFO_CFG: v = d.rxfifo_cfg; break;
    case DIFv2_MRPS_CTRL: v = d.mrps; break;
    case DIFv2_RPS_STAT: v = d.rx_packet; break;
    case DIFv2_RXFFS_STAT: v = (uint32_t)d.rx_n; break;
    case DIFv2_TXFIFO_CFG: v = d.txfifo_cfg; break;
    case DIFv2_TPS_CTRL: v = d.tps; break;
    case DIFv2_TXFFS_STAT: v = (uint32_t)d.txq_n; break;
    case DIFv2_ERRIRQSM: v = d.err_imsc; break;
    case DIFv2_ERRIRQSS: v = d.err_ris & d.err_imsc; break;
    case DIFv2_RIS: v = ris(); break;
    case DIFv2_IMSC: v = d.imsc; break;
    case DIFv2_MIS: v = ris() & d.imsc; break;
    case DIFv2_DMAE: v = d.dmae; break;
    case DIFv2_ICR: case DIFv2_ISR: case DIFv2_ERRIRQSC: v = 0; break;
    default:
        if (log_once(0x4449460100000000ull | a)) LOGW("lcd", "dif: read unknown +%04x pc=%08x", a, bus_cur_pc);
    }
    LOGT("lcd", "dif: R +%02x -> %08x pc=%08x", a, v, bus_cur_pc);
    return pmod_rd_sub(v, off, size);
}

static void dif_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (a >= DIFv2_TXD && a < DIFv2_RXD) { txd_write(val); return; }
    uint32_t *reg = NULL;
    switch (a) {
    case DIFv2_RUNCTRL: reg = &d.runctrl; break;
    case DIFv2_CON: reg = &d.con; break;
    case DIFv2_PERREG: reg = &d.perreg; break;
    case DIFv2_CSREG: reg = &d.csreg; break;
    case DIFv2_LCDTIM1: case DIFv2_LCDTIM2: reg = &d.lcdtim[(a - DIFv2_LCDTIM1) / 4]; break;
    case DIFv2_STARTLCDRD: reg = &d.startlcdrd; break;
    case DIFv2_COEFF_REG1: case DIFv2_COEFF_REG2: case DIFv2_COEFF_REG3: case DIFv2_OFFSET:
        reg = &d.coeff[(a - DIFv2_COEFF_REG1) / 4]; break;
    case DIFv2_PBCCON: reg = &d.pbccon; break;
    case DIFv2_BMREG0: case DIFv2_BMREG1: case DIFv2_BMREG2: case DIFv2_BMREG3: case DIFv2_BMREG4: case DIFv2_BMREG5:
        reg = &d.bmreg[(a - DIFv2_BMREG0) / 4]; break;
    case DIFv2_BCSEL0: case DIFv2_BCSEL1: reg = &d.bcsel[(a - DIFv2_BCSEL0) / 4]; break;
    case DIFv2_BCREG: reg = &d.bcreg; break;
    case DIFv2_INVERT_BIT: reg = &d.invert; break;
    case DIFv2_SYNC_CONFIG: reg = &d.sync_cfg; break;
    case DIFv2_SYNC_COUNT: reg = &d.sync_cnt; break;
    case DIFv2_BR: reg = &d.br; break;
    case DIFv2_FDIV: reg = &d.fdiv; break;
    case DIFv2_DEBUG: reg = &d.debug; break;
    case DIFv2_RXFIFO_CFG: reg = &d.rxfifo_cfg; break;
    case DIFv2_MRPS_CTRL: reg = &d.mrps; break;
    case DIFv2_TXFIFO_CFG: reg = &d.txfifo_cfg; break;
    case DIFv2_TPS_CTRL: reg = &d.tps; break;
    case DIFv2_ERRIRQSM: reg = &d.err_imsc; break;
    case DIFv2_IMSC: reg = &d.imsc; break;
    case DIFv2_DMAE: reg = &d.dmae; break;
    case DIFv2_CLC: case DIFv2_ERRIRQSC: case DIFv2_ICR: case DIFv2_ISR: break;
    default:
        if (log_once(0x4449460200000000ull | a)) LOGW("lcd", "dif: write unknown +%04x <- %08x pc=%08x", a, val, bus_cur_pc);
        return;
    }
    if (reg) *reg = pmod_wr_sub(*reg, off, val, size);
    if (a != DIFv2_STAT) LOGT("lcd", "dif: W +%02x <- %08x pc=%08x", a, reg ? *reg : val, bus_cur_pc);
    switch (a) {
    case DIFv2_CLC:
        pmod_clc_set(&d.clc, pmod_wr_sub(pmod_clc_get(&d.clc), off, val, size));
        drain();
        break;
    case DIFv2_RUNCTRL:
        if (!(d.runctrl & DIFv2_RUNCTRL_RUN) && d.in_packet) {
            LOGD("lcd", "dif: RUNCTRL=0 aborts TX packet (%u words left)", d.tx_rem);
            d.in_packet = false;
            d.tx_rem = 0;
        }
        drain();
        break;
    case DIFv2_STARTLCDRD:
        if (d.startlcdrd & DIFv2_STARTLCDRD_STARTREAD) {
            d.rd_pending = true;
            drain();
        } else d.rd_pending = false;
        break;
    case DIFv2_TPS_CTRL:
        d.tps &= DIFv2_TPS_CTRL_TPS;
        drain();
        break;
    case DIFv2_MRPS_CTRL:
        if (val && log_once(0x4449460000000005ull)) LOGW("lcd", "dif: MRPS_CTRL (serial RX) not modelled: %08x", val);
        break;
    case DIFv2_BMREG0: case DIFv2_BMREG1: case DIFv2_BMREG2: case DIFv2_BMREG3: case DIFv2_BMREG4: case DIFv2_BMREG5:
    case DIFv2_BCSEL0: case DIFv2_BCSEL1: case DIFv2_BCREG: case DIFv2_INVERT_BIT:
        update_mux();
        break;
    case DIFv2_ERRIRQSC: d.err_ris &= ~val; break;
    case DIFv2_ICR: d.isr &= ~val; break;
    case DIFv2_ISR: d.isr |= val; break;
    default: break;
    }
}

static const mmio_ops_t dif_ops = { dif_read, dif_write };

/* DMAC request 4 (TX) / 5 (RX) */
static uint32_t p_tx_want(void *o)
{
    if (!running() || !d.in_packet) return 0;
    unsigned per = 4 / tx_align();
    return (d.tx_rem + per - 1) / per;
}
static void p_tx_push(void *o, uint32_t v, unsigned width) { d.packet_done = false; tx_word(v, d.csreg); }
static bool p_tx_last(void *o) { return d.packet_done; }

/* DMA burst from RAM: the common case (8-bit parallel lanes, no GRACMD, CS1 active) muxes the words through the
 * byte tables and hands the bytes to the panel in chunks; anything else goes word by word through tx_word() */
static void p_tx_push_n(void *o, const void *src, uint32_t cnt, unsigned width)
{
    const uint8_t *s = src;
    uint32_t cs = d.csreg;
    unsigned align = tx_align(), per = 4 / align;
    bool nine;
    unsigned n = bsconf_n(cs, &nine);
    if (nine) n = 1;
    d.packet_done = false;
    if (width != 4 || !n || (cs & DIFv2_CSREG_GRACMD) || !cs1_active(cs) || !parallel() ||
        (d.pbccon & DIFv2_PBCCON_PBBCONV_MODE)) {
        for (uint32_t i = 0; i < cnt; i++, s += width) {
            uint32_t v = 0;
            memcpy(&v, s, width);
            d.packet_done = false;
            tx_word(v, cs);
        }
        return;
    }
    bool cd = cd_cmd(cs);
    /* RGB565 frames (pixel mode: byte-swapping mux, 4 bytes per word in order) into a panel in GRAM RGB565 mode:
     * the bus byte pairs are the little-endian halfwords of guest RAM -> hand the pixels over as they are */
    if (dif_px_fast && !cd && n == align && ((uintptr_t)s & 1) == 0) {
        const struct mux_cfg *m = mux_cur ? mux_cur : mux_resolve();
        int how = m->swap16[(cs & DIFv2_CSREG_CD) != 0] ? 0 : m->identity ? 1 : -1;
        if (how >= 0 && jbt_bus_write_px16((const uint16_t *)(const void *)s, cnt * 2, how)) {
            if (d.in_packet) {
                uint64_t take = (uint64_t)cnt * per;
                d.tx_rem -= take < d.tx_rem ? (uint32_t)take : d.tx_rem;
                if (d.tx_rem == 0) { d.in_packet = false; d.packet_done = true; }
            }
            d.tx_bytes += (uint64_t)cnt * 4;
            d.tx_words += cnt;
            st_fast_words += cnt;
            return;
        }
    }
    uint8_t buf[4096];
    unsigned k = 0;
    bool yuv3 = n == 3 && align == 4;
    for (uint32_t w = 0; w < cnt; w++, s += 4) {
        uint32_t v;
        memcpy(&v, s, 4);
        if (d.in_packet) {
            d.tx_rem -= d.tx_rem < per ? d.tx_rem : per;
            if (d.tx_rem == 0) { d.in_packet = false; d.packet_done = true; }
        }
        if (yuv3) v = yuv_tag(v);
        v = do_mux(v, cs);
        for (unsigned lane = 0; lane < per; lane++)
            for (unsigned i = 0; i < n; i++) buf[k++] = (uint8_t)(v >> (8 * (lane * align + i)));
        if (k > sizeof buf - 16) { jbt_bus_write_n(cd, buf, k); d.tx_bytes += k; k = 0; }
    }
    if (k) { jbt_bus_write_n(cd, buf, k); d.tx_bytes += k; }
    d.tx_words += cnt;
}
static uint32_t p_rx_avail(void *o) { return (uint32_t)d.rx_n; }
static uint32_t p_rx_pop(void *o, unsigned width)
{
    if (!d.rx_n) return 0;
    uint32_t v = d.rx[d.rx_head];
    d.rx_head = (d.rx_head + 1) % RXQ;
    d.rx_n--;
    return v;
}
static const dmac_periph_t dif_tx_periph = { "DIF TX", p_tx_want, p_tx_push, p_tx_last, NULL, NULL, NULL, p_tx_push_n };
static const dmac_periph_t dif_rx_periph = { "DIF RX", NULL, NULL, NULL, p_rx_avail, p_rx_pop, NULL };

static void dif_reset(void)
{
    memset(&d, 0, sizeof d);
    pmod_clc_init(&d.clc);
    pmod_clc_set(&d.clc, MOD_CLC_DISR);
    d.err_imsc = DIFv2_ERRIRQSM_RXFUFL | DIFv2_ERRIRQSM_RXFOFL | DIFv2_ERRIRQSM_TXFOFL | DIFv2_ERRIRQSM_PHASE;
    for (unsigned i = 0; i < 32; i++) {
        unsigned r = i / 6, sh = (i % 6) * 5;
        if (sh >= 15) sh++;
        d.bmreg[r] |= i << sh;
    }
    update_mux();
}

static int dif_init(void)
{
    const char *e = getenv("EL71_LCD_FAST");   /* 0 = byte path only (comparisons) */
    if (e && *e == '0') { dif_px_fast = false; LOGI("lcd", "dif: RGB565 pixel fast path off (EL71_LCD_FAST=0)"); }
    dif_reset();
    dmac_periph_register(DIF_DMA_REQ_TX, &dif_tx_periph);
    dmac_periph_register(DIF_DMA_REQ_RX, &dif_rx_periph);
    return mmio_map(DIF_BASE_ADDR, 0x10000, &dif_ops, NULL, "dif");
}

static void dif_fini(void)
{
    LOGI("lcd", "dif: %llu TX words (%llu as RGB565 pixels), %llu bus bytes (%llu dropped), %llu RX bytes, "
         "%llu YCbCr-tagged pixels", (unsigned long long)d.tx_words, (unsigned long long)st_fast_words,
         (unsigned long long)d.tx_bytes, (unsigned long long)d.dropped, (unsigned long long)d.rx_bytes,
         (unsigned long long)dif_yuv_words);
}

EL71_DEVICE(dif, .init = dif_init, .reset = dif_reset, .fini = dif_fini, .prio = 61);
