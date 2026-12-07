/* tests/test_lcd.c — M1-T8: DMAC + DIF + JBT6K71 synthetic tests (register sequences copied from the EL71 firmware
 * driver: command/data primitives A060A604/A0608AE0, pixel mode A060AE00, DMA job A04D1020.., ID read A060A640).
 *  lcd_frame_dma: panel init like the firmware, a 240x320 RGB565 test picture in guest RAM, 10 DIF TX packets of
 *                 3840 words through DMAC ch1 (M2P, DIF = flow controller) -> the shadow frame equals the picture
 *                 1:1, TC IRQ 37 raised/cleared, one display_frame_done(); PNG -> build/test-lcd.png.
 *  lcd_lli_partial: a 2-item LLI chain into a 40x30 window at (100,200) with BGR off, TC only at the end.
 *  lcd_id_read:     OSCILLATION read returns 0x7114 (RXFA=4: one byte per RXD; RXFA=1: packed word).
 *  dmac_m2m:        memory-to-memory copy with TC. */
#define _GNU_SOURCE
#include <string.h>
#include <unistd.h>
#include "test.h"
#include "dev.h"
#include "irq.h"
#include "lcd.h"
#include "display.h"
#include "timers.h"
#include "cpu_regs.h"

#define DIF  DIF_BASE_ADDR
#define DMAC DMAC_BASE_ADDR
#define TXD  (DIF + 0x8000)
#define RXD  (DIF + 0xC000)
#define BUF  0xA8700000u     /* 240*320*2 = 150 KB test picture */
#define LLI  0xA8740000u
#define M2M_SRC 0xA8741000u
#define M2M_DST 0xA8742000u

static void w(uint32_t a, uint32_t v)
{
    const mmio_region_t *m = mmio_find(a);
    if (m) m->ops->write(m->opaque, a - m->base, v, 4);
}
static uint32_t r(uint32_t a)
{
    const mmio_region_t *m = mmio_find(a);
    return m ? m->ops->read(m->opaque, a - m->base, 4) : 0xDEADBEEF;
}

/* firmware A060A604: command byte (CD=1) / A0608AE0: data byte (CD=0), each followed by a STAT.BSY poll */
static void fw_cmd8(uint8_t b)
{
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_CSREG, r(DIF + DIFv2_CSREG) | 1);
    w(DIF + DIFv2_RUNCTRL, 1);
    w(TXD, b);
    CHECK_EQ(r(DIF + DIFv2_STAT) & 1, 0);
}
static void fw_data8(uint8_t b)
{
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_CSREG, r(DIF + DIFv2_CSREG) & ~1u);
    w(DIF + DIFv2_RUNCTRL, 1);
    w(TXD, b);
}
static void jreg(uint16_t idx, uint16_t v)
{
    fw_cmd8(idx >> 8); fw_cmd8(idx & 0xFF);
    fw_data8(v >> 8); fw_data8(v & 0xFF);
}
static void jcmd(uint16_t idx) { fw_cmd8(idx >> 8); fw_cmd8(idx & 0xFF); }

/* command mode (A0608B1C): identity mux, CSREG BSCONF 1x8 */
static void cmd_mode(void)
{
    static const uint32_t bm[6] = { 0x14830820, 0x2d4920e6, 0x460f39ac, 0x5ed55272, 0x779b6b38, 0x3fe };
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_PERREG, r(DIF + DIFv2_PERREG) & ~2u);
    w(DIF + DIFv2_CSREG, (r(DIF + DIFv2_CSREG) | 0x10) & ~0x60u);
    w(DIF + DIFv2_RUNCTRL, 1);
    w(DIF + DIFv2_RUNCTRL, 0);
    for (int i = 0; i < 6; i++) w(DIF + DIFv2_BMREG0 + 4 * i, bm[i]);
    w(DIF + DIFv2_RUNCTRL, 1);
}
/* pixel mode (A060AE00): byte-swapping mux, CSREG BSCONF 4x8 */
static void pixel_mode(void)
{
    static const uint32_t bm[6] = { 0x358b2928, 0x0c4101ee, 0x670718a4, 0x7fdd737a, 0x56934a30, 0x2f6 };
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_CSREG, ((r(DIF + DIFv2_CSREG) | 0x10) | 0x60) & ~1u);   /* CD=0: pixel data (fw: CSREG 0x72) */
    w(DIF + DIFv2_RUNCTRL, 1);
    w(DIF + DIFv2_RUNCTRL, 0);
    for (int i = 0; i < 6; i++) w(DIF + DIFv2_BMREG0 + 4 * i, bm[i]);
    w(DIF + DIFv2_RUNCTRL, 1);
}

static void dif_init_like_fw(void)
{
    jbt_reset();
    w(DIF + DIFv2_CLC, 0x100);
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_TXFIFO_CFG, 0x00010203);
    w(DIF + DIFv2_PERREG, 1);
    w(DIF + DIFv2_CSREG, 0x02);
    w(DIF + DIFv2_LCDTIM1, 0x500);
    w(DIF + DIFv2_LCDTIM2, 0x02020500);
    w(DIF + DIFv2_RUNCTRL, 1);
    w(DMAC + DMAC_CONFIG, 1);
    cmd_mode();
    /* JBT6K71 init sequence as the firmware sends it (trace of A077E2E4) */
    static const uint16_t init[][2] = {
        { 0x000, 0x0001 }, { 0x001, 0x0027 }, { 0x002, 0x0200 }, { 0x003, 0x0120 }, { 0x007, 0x4004 },
        { 0x00d, 0x0011 }, { 0x012, 0x0303 }, { 0x013, 0x0102 }, { 0x01c, 0x0000 }, { 0x102, 0x00f6 },
        { 0x103, 0x0007 }, { 0x105, 0x0111 }, { 0x300, 0x0200 }, { 0x301, 0x0002 }, { 0x302, 0x0000 },
        { 0x303, 0x0300 }, { 0x304, 0x0700 }, { 0x305, 0x0070 }, { 0x402, 0x0000 }, { 0x403, 0x013f },
        { 0x100, 0xc010 }, { 0x101, 0x0001 },
    };
    for (unsigned i = 0; i < ARRAY_SIZE(init); i++) jreg(init[i][0], init[i][1]);
}

static void set_window(int x0, int x1, int y0, int y1)
{
    jreg(0x406, x0); jreg(0x407, x1); jreg(0x408, y0); jreg(0x409, y1);
    jreg(0x200, x1);   /* ID=10: x decrements, starts at the window end */
    jreg(0x201, y0);
}

static bool wait_channel_idle(int ch)
{
    for (int i = 0; i < 2000; i++) {
        timers_run_due();
        if (!(r(DMAC + DMAC_EN_CHAN) & (1u << ch))) return true;
        usleep(100);
    }
    return false;
}

static uint16_t pattern(int x, int y)
{
    /* gradients + a white border + a diagonal, so orientation/byte order/colour order errors all show */
    if (x == 0 || y == 0 || x == LCD_W - 1 || y == LCD_H - 1) return 0xFFFF;
    if (x == y / 2) return 0x0000;
    if (y < 40) return 0xF800;                       /* red band at the top */
    if (x < 30) return 0x001F;                       /* blue band at the left */
    return (uint16_t)(((x * 31 / LCD_W) << 11) | (((y * 63) / LCD_H) << 5) | ((x + y) & 31));
}

static int frames_seen;
static rect_t last_dirty;
static void listener(const display_t *d, rect_t dr) { frames_seen++; last_dirty = dr; }
static void add_listener(void)
{
    static int added;
    if (!added++) display_add_listener(listener);
}

static void dma_job(int ch, uint32_t src, uint32_t words, uint32_t lli)
{
    uint32_t base = DMAC + 0x100 + 0x20 * ch;
    w(base + 0x00, src);
    w(base + 0x04, TXD);
    w(base + 0x08, lli);
    w(base + 0x0C, 0x9f491000);   /* SBSize 4, DBSize 8, 32-bit, AHB2, SI+DI, TC IRQ */
    w(base + 0x10, 0xe900);       /* dst periph 4 (DIF TX), flow M2P/peripheral, ITC+IE */
    w(DIF + DIFv2_TPS_CTRL, words);
    w(base + 0x10, r(base + 0x10) | 1);
}

TEST(lcd_frame_dma)
{
    add_listener();
    dif_init_like_fw();
    lcd_flush();
    uint16_t *buf = (uint16_t *)(uintptr_t)BUF;
    for (int y = 0; y < LCD_H; y++)
        for (int x = 0; x < LCD_W; x++) buf[y * LCD_W + x] = pattern(x, y);

    set_window(0, LCD_W - 1, 0, LCD_H - 1);
    jcmd(0x202);
    pixel_mode();
    frames_seen = 0;
    const uint32_t words = 3840;   /* as the firmware: 10 packets per full frame */
    for (int pkt = 0; pkt < 10; pkt++) {
        dma_job(1, BUF + pkt * words * 4, words, 0);
        CHECK(r(DMAC + DMAC_EN_CHAN) & 2);           /* still "in flight" right after enable */
        CHECK(wait_channel_idle(1));
        CHECK_EQ(r(DMAC + DMAC_TC_STATUS), 2);
        CHECK_EQ(r(DMAC + DMAC_RAW_TC_STATUS), 2);
        CHECK_EQ(irq_level(DMAC_IRQ_CH0 + 1), 1);
        w(DMAC + DMAC_TC_CLEAR, 2);
        CHECK_EQ(irq_level(DMAC_IRQ_CH0 + 1), 0);
        CHECK_EQ(r(DMAC + DMAC_TC_STATUS), 0);
    }
    cmd_mode();
    CHECK_EQ(frames_seen, 1);
    CHECK_EQ(last_dirty.x0, 0); CHECK_EQ(last_dirty.y0, 0);
    CHECK_EQ(last_dirty.x1, LCD_W); CHECK_EQ(last_dirty.y1, LCD_H);
    const display_t *d = display_get();
    int bad = 0;
    for (int y = 0; y < LCD_H; y++)
        for (int x = 0; x < LCD_W; x++)
            if (d->pix[y * d->stride + x] != pattern(x, y)) {
                if (bad++ < 5) printf("  pixel (%d,%d) = %04x, want %04x\n", x, y, d->pix[y * d->stride + x], pattern(x, y));
            }
    CHECK_EQ(bad, 0);
    CHECK_EQ(display_write_png("build/test-lcd.png"), 0);
    CHECK_EQ(lcd_get_stats()->pixels >= (uint64_t)LCD_W * LCD_H, 1);
}

TEST(lcd_lli_partial)
{
    add_listener();
    dif_init_like_fw();
    lcd_flush();
    int x0 = 100, y0 = 200, ww = 40, hh = 30;
    uint16_t outside = display_get()->pix[(y0 - 1) * LCD_W + x0];
    uint16_t *buf = (uint16_t *)(uintptr_t)BUF;
    for (int i = 0; i < ww * hh; i++) buf[i] = (uint16_t)(0x07E0 ^ i);
    set_window(x0, x0 + ww - 1, y0, y0 + hh - 1);
    jcmd(0x202);
    pixel_mode();
    frames_seen = 0;
    /* item 1: first half, LLI -> item 2 (second half), TC only at the end; the DIF packet covers both */
    uint32_t half = ww * hh / 4;   /* words */
    uint32_t *l = (uint32_t *)(uintptr_t)LLI;
    l[0] = BUF + half * 4; l[1] = TXD; l[2] = 0; l[3] = 0x9f491000;
    dma_job(2, BUF, half, LLI);
    for (int i = 0; i < 2000 && !(r(DMAC + DMAC_RAW_TC_STATUS) & 4); i++) { timers_run_due(); usleep(100); }
    /* item 1 (I=1) done -> TC; the channel continues with item 2 and waits for the next DIF packet */
    CHECK_EQ(r(DMAC + DMAC_RAW_TC_STATUS) & 4, 4);
    CHECK(r(DMAC + DMAC_EN_CHAN) & 4);
    CHECK_EQ(r(DMAC + 0x100 + 0x20 * 2), BUF + half * 4);
    w(DMAC + DMAC_TC_CLEAR, 4);
    w(DIF + DIFv2_TPS_CTRL, half);
    CHECK(wait_channel_idle(2));
    CHECK_EQ(r(DMAC + DMAC_RAW_TC_STATUS) & 4, 4);
    w(DMAC + DMAC_TC_CLEAR, 4);
    cmd_mode();
    CHECK_EQ(frames_seen, 1);
    CHECK_EQ(last_dirty.x0, x0); CHECK_EQ(last_dirty.y0, y0);
    CHECK_EQ(last_dirty.x1, x0 + ww); CHECK_EQ(last_dirty.y1, y0 + hh);
    const display_t *d = display_get();
    int bad = 0;
    for (int y = 0; y < hh; y++)
        for (int x = 0; x < ww; x++)
            if (d->pix[(y0 + y) * d->stride + x0 + x] != (uint16_t)(0x07E0 ^ (y * ww + x))) bad++;
    CHECK_EQ(bad, 0);
    CHECK_EQ(d->pix[(y0 - 1) * d->stride + x0], outside);   /* outside the window: untouched */
}

TEST(lcd_id_read)
{
    dif_init_like_fw();
    uint64_t ids = lcd_get_stats()->id_reads;
    /* bsp lcd-transport style: RXFA=4, one byte per RXD */
    jcmd(0x000);
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_RXFIFO_CFG, 0x00010202);
    w(DIF + DIFv2_CSREG, r(DIF + DIFv2_CSREG) & ~1u);
    w(DIF + DIFv2_STARTLCDRD, 0);
    w(DIF + DIFv2_RUNCTRL, 1);
    w(DIF + DIFv2_STARTLCDRD, 1 | (1 << 1));
    CHECK_EQ(r(DIF + DIFv2_RXFFS_STAT), 2);
    CHECK_EQ(r(RXD) & 0xFF, 0x71);
    CHECK_EQ(r(RXD) & 0xFF, 0x14);
    CHECK_EQ(r(DIF + DIFv2_RXFFS_STAT), 0);
    CHECK_EQ(r(DIF + DIFv2_STAT) & 1, 0);
    w(DIF + DIFv2_STARTLCDRD, 0);
    /* firmware A060A640 style: STARTLCDRD written with RUNCTRL=0, read starts on RUN; default RXFA -> packed word */
    jcmd(0x000);
    w(DIF + DIFv2_RXFIFO_CFG, 0);
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_STARTLCDRD, 3);
    CHECK_EQ(r(DIF + DIFv2_RXFFS_STAT), 0);
    w(DIF + DIFv2_RUNCTRL, 1);
    CHECK_EQ(r(DIF + DIFv2_STAT) & 1, 0);
    CHECK_EQ(r(RXD), 0x1471);
    CHECK_EQ(lcd_get_stats()->id_reads, ids + 2);
    /* RUN toggles later must not repeat the read */
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_RUNCTRL, 1);
    CHECK_EQ(r(DIF + DIFv2_RXFFS_STAT), 0);
    /* register read-back: ENTRY_MODE */
    jcmd(0x003);
    w(DIF + DIFv2_STARTLCDRD, 3);
    CHECK_EQ(r(RXD), 0x2001);
    w(DIF + DIFv2_STARTLCDRD, 0);
}

TEST(dmac_m2m)
{
    w(DMAC + DMAC_CONFIG, 1);
    uint8_t *s = (uint8_t *)(uintptr_t)M2M_SRC, *dd = (uint8_t *)(uintptr_t)M2M_DST;
    for (int i = 0; i < 256; i++) { s[i] = (uint8_t)(i * 7 + 3); dd[i] = 0; }
    uint32_t base = DMAC + 0x100 + 0x20 * 3;
    w(base + 0x00, M2M_SRC);
    w(base + 0x04, M2M_DST);
    w(base + 0x08, 0);
    w(base + 0x0C, 0x8C000000u | (2u << 18) | (2u << 21) | 64);   /* I, SI, DI, 32-bit, 64 items */
    w(base + 0x10, (1u << 15) | 1);
    CHECK(wait_channel_idle(3));
    CHECK_EQ(memcmp(s, dd, 256), 0);
    CHECK_EQ(r(DMAC + DMAC_TC_STATUS), 8);
    CHECK_EQ(irq_level(DMAC_IRQ_CH0 + 3), 1);
    w(DMAC + DMAC_TC_CLEAR, 8);
    CHECK_EQ(irq_level(DMAC_IRQ_CH0 + 3), 0);
}

/* lcd_px_fast_equiv: the RGB565 pixel fast path (dif.c p_tx_push_n -> jbt_bus_write_px16) against the byte path
 * (dif_px_fast = false): random entry modes (AM, ID0/ID1, BGR), SS/UD, windows, start addresses, packet splits,
 * byte-swapping and identity mux, a stray data byte before the stream (pixel misaligned -> fallback); shadow frame,
 * dirty box, frame count and pixel count must be identical. */
static uint32_t rnd_state = 12345;
static uint32_t rnd(void) { rnd_state = rnd_state * 1103515245u + 12345u; return rnd_state >> 8; }

static void ident_data_mode(void)   /* identity mux but BSCONF 4x8 data: bytes in LE order (swap = 1 case) */
{
    static const uint32_t bm[6] = { 0x14830820, 0x2d4920e6, 0x460f39ac, 0x5ed55272, 0x779b6b38, 0x3fe };
    w(DIF + DIFv2_RUNCTRL, 0);
    w(DIF + DIFv2_CSREG, ((r(DIF + DIFv2_CSREG) | 0x10) | 0x60) & ~1u);
    for (int i = 0; i < 6; i++) w(DIF + DIFv2_BMREG0 + 4 * i, bm[i]);
    w(DIF + DIFv2_RUNCTRL, 1);
}

static int fe_frames;
static rect_t fe_dirty;
static void fe_listener(const display_t *d, rect_t dr) { fe_frames++; fe_dirty = dr; }

static void fe_case(uint32_t seed, bool fast, uint16_t *snap, uint64_t *px, rect_t *dirty, int *frames)
{
    static int added;
    if (!added++) display_add_listener(fe_listener);
    rnd_state = seed;
    dif_px_fast = false;
    dif_init_like_fw();
    /* known GRAM + shadow frame: full window, default orientation, through the byte path */
    uint16_t *buf = (uint16_t *)(uintptr_t)BUF;
    for (int i = 0; i < LCD_W * LCD_H; i++) buf[i] = (uint16_t)(i * 2654435761u >> 7);
    set_window(0, LCD_W - 1, 0, LCD_H - 1);
    jcmd(0x202);
    pixel_mode();
    for (int pkt = 0; pkt < 10; pkt++) { dma_job(1, BUF + pkt * 3840 * 4, 3840, 0); CHECK(wait_channel_idle(1)); w(DMAC + DMAC_TC_CLEAR, 2); }
    cmd_mode();
    lcd_flush();
    dif_px_fast = fast;
    uint16_t entry = (uint16_t)((rnd() & 0x38) | ((rnd() & 1) ? 0x1000 : 0));
    jreg(0x001, (rnd() & 1) ? 0x0127 : 0x0027);
    jreg(0x100, (rnd() & 1) ? 0xc010 : 0xc810);
    jreg(0x003, entry);
    int x0 = (int)(rnd() % LCD_W), x1 = x0 + (int)(rnd() % (LCD_W - x0));
    int y0 = (int)(rnd() % LCD_H), y1 = y0 + (int)(rnd() % (LCD_H - y0));
    if (rnd() % 3 == 0) { x0 = 0; x1 = LCD_W - 1; y0 = 0; y1 = LCD_H - 1; }
    jreg(0x406, x0); jreg(0x407, x1); jreg(0x408, y0); jreg(0x409, y1);
    jreg(0x200, x0 + (int)(rnd() % (x1 - x0 + 1)));
    jreg(0x201, y0 + (int)(rnd() % (y1 - y0 + 1)));
    jcmd(0x202);
    if (rnd() % 4 == 0) fw_data8((uint8_t)rnd());   /* stray byte: the stream is off by one byte */
    if (rnd() & 1) pixel_mode(); else ident_data_mode();
    for (int i = 0; i < LCD_W * LCD_H; i++) buf[i] = (uint16_t)rnd();
    uint32_t total = (uint32_t)(x1 - x0 + 1) * (uint32_t)(y1 - y0 + 1);
    uint32_t words = (total * (1 + rnd() % 3) / 2 + 1) / 2;   /* half to 1.5 windows */
    if (words > (uint32_t)LCD_W * LCD_H / 2) words = LCD_W * LCD_H / 2;
    uint32_t done = 0;
    fe_frames = 0;
    while (done < words) {
        uint32_t n = 1 + rnd() % 5000;
        if (n > words - done) n = words - done;
        dma_job(1, BUF + done * 4, n, 0);
        CHECK(wait_channel_idle(1));
        w(DMAC + DMAC_TC_CLEAR, 2);
        done += n;
    }
    cmd_mode();
    lcd_flush();
    const display_t *d = display_get();
    for (int y = 0; y < LCD_H; y++) memcpy(snap + y * LCD_W, d->pix + y * d->stride, LCD_W * 2);
    *px = lcd_get_stats()->pixels;
    *dirty = fe_dirty;
    *frames = fe_frames;
    dif_px_fast = true;
}

TEST(lcd_px_fast_equiv)
{
    static uint16_t a[LCD_W * LCD_H], b[LCD_W * LCD_H];
    int bad_cases = 0;
    for (uint32_t seed = 1; seed <= 40; seed++) {
        uint64_t pa0 = lcd_get_stats()->pixels, pa, pb0, pb;
        rect_t da, db;
        int fa, fb;
        fe_case(seed * 7919u, true, a, &pa, &da, &fa);
        pb0 = lcd_get_stats()->pixels;
        fe_case(seed * 7919u, false, b, &pb, &db, &fb);
        bool same = !memcmp(a, b, sizeof a) && pa - pa0 == pb - pb0 && fa == fb &&
                    !memcmp(&da, &db, sizeof da);
        if (!same && bad_cases++ < 3)
            printf("  seed %u: frame %s, pixels %llu/%llu, frames %d/%d, dirty %d,%d-%d,%d / %d,%d-%d,%d\n", seed,
                   memcmp(a, b, sizeof a) ? "DIFFERS" : "same", (unsigned long long)(pa - pa0),
                   (unsigned long long)(pb - pb0), fa, fb, da.x0, da.y0, da.x1, da.y1, db.x0, db.y0, db.x1, db.y1);
    }
    CHECK_EQ(bad_cases, 0);
}
