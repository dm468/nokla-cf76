/* dev/jbt6k71.c — Toshiba JBT6K71 panel (EL71 main display) on the DIF 8-bit parallel bus (M1-T8, lcd.h).
 * Port of pmb887x-emu ssc/lcd_common.c + ssc/lcd_jbt6k71.c (GPL-2.0): 2-byte command index (CD=command), 2-byte
 * big-endian parameters, GRAM_DATA (0x202) enters RAM mode (pixels until the next command), window + address counter
 * with AM/ID directions, pixel formats RGB565 / RGB666 (TRI/DFM), BGR, SS/UD transform with the board rotation 180,
 * reads: register value (OSCILLATION 0x000 -> device code 0x7114), GRAM read with one dummy pixel.
 * GRAM is kept as RGB565 in panel coordinates; every pixel is also written (transformed) into the display.h shadow
 * frame and marked dirty.  lcd_flush() -> display_frame_done() when the GRAM window has been filled completely
 * (the firmware sets the window to the area it updates, then streams it in DMA packets), or 50 ms after the last
 * pixel of an incomplete window. */
#include <string.h>
#include <stdlib.h>
#include "lcd.h"
#include "display.h"
#include "timers.h"
#include "log.h"
#include "mem.h"

#define W LCD_W
#define H LCD_H
#define DEVICE_CODE 0x7114
#define MAX_REGS 0x800

enum { R_OSC = 0x000, R_DRIVER_OUT = 0x001, R_ENTRY = 0x003, R_DISP_CTRL = 0x100, R_ADDR_LO = 0x200,
       R_ADDR_HI = 0x201, R_GRAM = 0x202, R_HSTART = 0x406, R_HEND = 0x407, R_VSTART = 0x408, R_VEND = 0x409 };
#define ENTRY_AM   (1u << 3)
#define ENTRY_ID0  (1u << 4)
#define ENTRY_ID1  (1u << 5)
#define ENTRY_BGR  (1u << 12)
#define ENTRY_DFM_SHIFT 13
#define ENTRY_TRI  (1u << 15)
#define DOC_SS     (1u << 8)
#define DC_UD      (1u << 11)

enum { WR_NONE, WR_CMD, WR_PARAM, WR_RAM };
enum { PF_RGB565, PF_666_882, PF_666_288, PF_666_666, PF_BAD };

static struct {
    uint16_t regs[MAX_REGS];
    uint16_t gram[W * H];
    int state;
    uint8_t fifo[8];
    int nfifo;
    uint32_t cur_cmd;
    int cur_params;
    bool last_cmd;           /* CD state of the previous strobe (edge: data -> command leaves RAM mode) */
    int fmt, bpp;
    bool am_vert, inc_x, inc_y, bgr;
    bool inv_x, inv_y;       /* output transform (rotation 180 folded in) */
    int x, y;
    int wx1, wx2, wy1, wy2;
    uint32_t tmp;
    int tmp_n, rd_dummy, rd_index;
    uint32_t ram_px;         /* pixels since GRAM_DATA: a full window = end of frame -> lcd_flush() */
    bool dirty;
    htimer_t *flush_timer;
    int bx0, by0, bx1, by1;  /* dirty box of the shadow frame since the last flush (bx0 >= bx1: empty) */
    uint16_t *out;           /* display.h shadow frame (fixed buffer) and its stride */
    int ostride;
} p;

static lcd_stats_t st;
const lcd_stats_t *lcd_get_stats(void) { return &st; }
uint16_t jbt_reg(unsigned idx) { return idx < MAX_REGS ? p.regs[idx] : 0; }

static inline int clampi(int v, int hi) { return v < 0 ? 0 : v > hi ? hi : v; }

static inline uint16_t out_px(uint16_t v)
{
    if (!p.bgr) return v;
    return (uint16_t)((v & 0x07E0) | (v >> 11) | ((v & 0x1F) << 11));
}

static inline void put_out(int x, int y, uint16_t v)
{
    int ox = p.inv_x ? W - 1 - x : x, oy = p.inv_y ? H - 1 - y : y;
    p.out[oy * p.ostride + ox] = out_px(v);
    /* dirty box kept here and handed to display.h once per flush (per-pixel display_mark_dirty calls cost ~6 % of
     * the CPU in Java/MMI animations) */
    if (p.bx0 >= p.bx1) { p.bx0 = ox; p.bx1 = ox + 1; p.by0 = oy; p.by1 = oy + 1; return; }
    if (ox < p.bx0) p.bx0 = ox; else if (ox >= p.bx1) p.bx1 = ox + 1;
    if (oy < p.by0) p.by0 = oy; else if (oy >= p.by1) p.by1 = oy + 1;
}

static void push_dirty(void)
{
    if (p.bx0 < p.bx1) display_mark_dirty(p.bx0, p.by0, p.bx1, p.by1);
    p.bx0 = p.bx1 = 0;
}

static void rerender(void)
{
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            display_t *d = display_get();
            int ox = p.inv_x ? W - 1 - x : x, oy = p.inv_y ? H - 1 - y : y;
            d->pix[oy * d->stride + ox] = out_px(p.gram[y * W + x]);
        }
    display_mark_dirty(0, 0, W, H);
    p.dirty = true;
}

static void update_state(void)
{
    uint16_t e = p.regs[R_ENTRY];
    unsigned dfm = (e >> ENTRY_DFM_SHIFT) & 3;
    bool tri = (e & ENTRY_TRI) != 0;
    int fmt = PF_BAD;
    if (!tri && dfm == 0) fmt = PF_RGB565;
    else if (tri && dfm == 1) fmt = PF_666_882;
    else if (tri && dfm == 2) fmt = PF_666_288;
    else if (tri && dfm == 3) fmt = PF_666_666;
    if (fmt == PF_BAD) {   /* like the emu: keep the old state until a valid one is written */
        LOGW("lcd", "jbt6k71: invalid ENTRY_MODE %04x (TRI=%d DFM=%u)", e, tri, dfm);
        return;
    }
    p.am_vert = (e & ENTRY_AM) != 0;
    p.inc_x = (e & ENTRY_ID0) != 0;
    p.inc_y = (e & ENTRY_ID1) != 0;
    if (fmt != p.fmt) { p.fmt = fmt; p.bpp = fmt == PF_RGB565 ? 2 : 3; p.tmp = 0; p.tmp_n = 0; }
    bool flip_h = (p.regs[R_DRIVER_OUT] & DOC_SS) != 0, flip_v = !(p.regs[R_DISP_CTRL] & DC_UD);
    /* board: rotation 180 (siemens-el71.toml); 180 + flip_h + flip_v == identity */
    bool inv_x = !flip_h, inv_y = !flip_v, bgr = (e & ENTRY_BGR) != 0;
    if (inv_x != p.inv_x || inv_y != p.inv_y || bgr != p.bgr) {
        p.inv_x = inv_x; p.inv_y = inv_y; p.bgr = bgr;
        rerender();
    }
    LOGD("lcd", "jbt6k71: entry=%04x am=%s id=%d%d fmt=%d bgr=%d ss=%d ud=%d", e, p.am_vert ? "vert" : "horiz",
         p.inc_y, p.inc_x, p.fmt, p.bgr, flip_h, !flip_v);
}

static inline bool step_x(void)
{
    if (p.inc_x) { if (++p.x > p.wx2) { p.x = p.wx1; return true; } }
    else if (--p.x < p.wx1) { p.x = p.wx2; return true; }
    return false;
}
static inline bool step_y(void)
{
    if (p.inc_y) { if (++p.y > p.wy2) { p.y = p.wy1; return true; } }
    else if (--p.y < p.wy1) { p.y = p.wy2; return true; }
    return false;
}
static inline void incr_px(void)
{
    if (p.am_vert) { if (step_y()) step_x(); }
    else if (step_x()) step_y();
}

static uint16_t decode_px(uint32_t v)
{
    unsigned r, g, b;
    switch (p.fmt) {
    case PF_RGB565: return (uint16_t)v;
    case PF_666_882: r = (v >> 18) & 63; g = (v >> 12) & 63; b = (v >> 6) & 63; break;
    case PF_666_288: r = (v >> 12) & 63; g = (v >> 6) & 63; b = v & 63; break;
    default:         r = (v >> 18) & 63; g = (v >> 10) & 63; b = (v >> 2) & 63; break;
    }
    return (uint16_t)((r >> 1) << 11 | g << 5 | (b >> 1));
}
static uint32_t encode_px(uint16_t v)
{
    unsigned r = (v >> 11) << 1 | (v >> 15), g = (v >> 5) & 63, b = (v & 31) << 1 | ((v >> 4) & 1);
    switch (p.fmt) {
    case PF_RGB565: return v;
    case PF_666_882: return r << 18 | g << 12 | b << 6;
    case PF_666_288: return r << 12 | g << 6 | b;
    default:         return r << 18 | g << 10 | b << 2;
    }
}

static void set_ram_mode(bool on)
{
    p.state = on ? WR_RAM : WR_NONE;
    p.tmp = 0;
    p.tmp_n = 0;
    p.rd_dummy = on ? p.bpp : 0;    /* gram_read_dummy_pixels = 1 */
    p.ram_px = 0;
    p.nfifo = 0;
}

static void on_flush_timer(void *o) { lcd_flush(); }

static inline void write_pixel(uint16_t v)
{
    p.gram[p.y * W + p.x] = v;
    put_out(p.x, p.y, v);
    st.pixels++;
    if (!p.dirty) {
        p.dirty = true;
        if (p.flush_timer) htimer_mod_in(p.flush_timer, 50000000ull);
    }
    incr_px();
    if (++p.ram_px >= (uint32_t)(p.wx2 - p.wx1 + 1) * (uint32_t)(p.wy2 - p.wy1 + 1)) {
        p.ram_px = 0;
        lcd_flush();
    }
}

void poweroff_lcd_reg(uint32_t reg, uint16_t v);   /* src/poweroff.c */

static void reg_write(uint32_t cmd, uint16_t v)
{
    st.params++;
    if (cmd >= MAX_REGS) { LOGW("lcd", "jbt6k71: write to unknown reg %04x = %04x", cmd, v); return; }
    LOGT("lcd", "jbt6k71: R%03x <- %04x", cmd, v);
    if (cmd < R_ADDR_LO && p.regs[cmd] != v) poweroff_lcd_reg(cmd, v);   /* M2-L: panel power/display control */
    p.regs[cmd] = v;
    switch (cmd) {
    case R_DRIVER_OUT: case R_ENTRY: case R_DISP_CTRL: update_state(); break;
    case R_ADDR_LO: p.x = clampi(v, W - 1); break;
    case R_ADDR_HI: p.y = clampi(v, H - 1); break;
    case R_HSTART: p.wx1 = clampi(v, W - 1); break;
    case R_HEND: p.wx2 = clampi(v, W - 1); break;
    case R_VSTART: p.wy1 = clampi(v, H - 1); break;
    case R_VEND: p.wy2 = clampi(v, H - 1); break;
    default: break;
    }
}

static void handle_command(uint8_t b)
{
    if (p.state != WR_CMD) {
        if (p.state == WR_PARAM && p.nfifo) LOGT("lcd", "jbt6k71: cmd %04x: too few params", p.cur_cmd);
        p.nfifo = 0;
        p.state = WR_CMD;
    }
    p.fifo[p.nfifo++] = b;
    if (p.nfifo < 2) return;
    p.cur_cmd = (uint32_t)p.fifo[0] << 8 | p.fifo[1];
    p.nfifo = 0;
    st.cmds++;
    p.state = WR_PARAM;
    p.rd_index = 0;
    if (p.cur_cmd == R_GRAM) { set_ram_mode(true); p.cur_params = 0; return; }
    p.cur_params = 1;
}

static void handle_param(uint8_t b)
{
    if (p.state == WR_CMD) { p.nfifo = 0; p.state = WR_NONE; return; }
    if (p.state != WR_PARAM) {
        if (log_once(0x4A42540000000000ull | b)) LOGD("lcd", "jbt6k71: unexpected data %02x (cmd %04x)", b, p.cur_cmd);
        return;
    }
    p.fifo[p.nfifo++] = b;
    if (p.nfifo < 2) return;
    reg_write(p.cur_cmd, (uint16_t)(p.fifo[0] << 8 | p.fifo[1]));
    p.nfifo = 0;
    p.cur_cmd = 0;
    p.cur_params = 0;
    p.state = WR_NONE;
}

static inline void bus_write1(bool cmd, uint8_t b)
{
    if (cmd && !p.last_cmd && p.state == WR_RAM) set_ram_mode(false);
    p.last_cmd = cmd;
    if (p.state == WR_RAM && !cmd) {
        p.tmp = p.tmp << 8 | b;
        if (++p.tmp_n == p.bpp) {
            write_pixel(decode_px(p.tmp));
            p.tmp = 0;
            p.tmp_n = 0;
        }
        return;
    }
    if (cmd) handle_command(b);
    else handle_param(b);
}

void jbt_bus_write(bool cmd, uint8_t b) { bus_write1(cmd, b); }

/* RGB565 GRAM stream (what the firmware uses for frames): runs along the address-counter direction (AM, ID0/ID1)
 * up to the window edge, written with strides instead of per-pixel write_pixel() */
static void write_run_565(const uint8_t *b, unsigned npx)
{
    uint32_t total = (uint32_t)(p.wx2 - p.wx1 + 1) * (uint32_t)(p.wy2 - p.wy1 + 1);
    while (npx) {
        int x = p.x, y = p.y;
        int c = p.am_vert ? y : x, lo = p.am_vert ? p.wy1 : p.wx1, hi = p.am_vert ? p.wy2 : p.wx2;
        bool inc = p.am_vert ? p.inc_y : p.inc_x;
        unsigned run = inc ? (c <= hi ? (unsigned)(hi - c + 1) : 1) : (c >= lo ? (unsigned)(c - lo + 1) : 1);
        if (run > npx) run = npx;
        if (p.ram_px < total && run > total - p.ram_px) run = total - p.ram_px;
        if (!run) run = 1;
        int d = inc ? 1 : -1;
        int gs = p.am_vert ? d * W : d;
        int ox = p.inv_x ? W - 1 - x : x, oy = p.inv_y ? H - 1 - y : y;
        int os = p.am_vert ? (p.inv_y ? -d : d) * p.ostride : (p.inv_x ? -d : d);
        uint16_t *g = &p.gram[y * W + x], *o = &p.out[oy * p.ostride + ox];
        for (unsigned j = 0; j < run; j++, b += 2, g += gs, o += os) {
            uint16_t v = (uint16_t)(b[0] << 8 | b[1]);
            *g = v;
            *o = out_px(v);
        }
        int ex = p.am_vert ? ox : ox + (p.inv_x ? -d : d) * ((int)run - 1);
        int ey = p.am_vert ? oy + (p.inv_y ? -d : d) * ((int)run - 1) : oy;
        int x0 = ox < ex ? ox : ex, x1 = (ox < ex ? ex : ox) + 1, y0 = oy < ey ? oy : ey, y1 = (oy < ey ? ey : oy) + 1;
        if (p.bx0 >= p.bx1) { p.bx0 = x0; p.bx1 = x1; p.by0 = y0; p.by1 = y1; }
        else {
            if (x0 < p.bx0) p.bx0 = x0;
            if (x1 > p.bx1) p.bx1 = x1;
            if (y0 < p.by0) p.by0 = y0;
            if (y1 > p.by1) p.by1 = y1;
        }
        st.pixels += run;
        npx -= run;
        if (!p.dirty) {
            p.dirty = true;
            if (p.flush_timer) htimer_mod_in(p.flush_timer, 50000000ull);
        }
        if (p.am_vert) p.y += d * ((int)run - 1);   /* the last pixel steps like incr_px() (wraps at the edge) */
        else p.x += d * ((int)run - 1);
        incr_px();
        p.ram_px += run;
        if (p.ram_px >= total) { p.ram_px = 0; lcd_flush(); }
    }
}

/* Pixels already assembled (DIF fast path, lcd.h): same effect as write_run_565 on their big-endian byte pairs.
 * Inner loops per stride case: the frame runs of the firmware are horizontal (AM=0), GRAM x decrementing and the
 * shadow frame incrementing (board rotation), so the common loops are plain +-1 strides the compiler unrolls. */
static inline uint16_t px_get(const uint16_t *s, int swap) { uint16_t v = *s; return swap ? (uint16_t)(v >> 8 | v << 8) : v; }

#define PX_LOOP(GS, OS)                                                                                  \
    for (unsigned j = 0; j < run; j++) {                                                                 \
        uint16_t v = px_get(src + j, swap);                                                              \
        g[(GS) * (int)j] = v;                                                                            \
        o[(OS) * (int)j] = bgr ? (uint16_t)((v & 0x07E0) | (v >> 11) | ((v & 0x1F) << 11)) : v;         \
    }

static void px_copy(uint16_t *g, int gs, uint16_t *o, int os, const uint16_t *src, unsigned run, int swap, bool bgr)
{
    if (gs == -1 && os == 1) { PX_LOOP(-1, 1) }
    else if (gs == 1 && os == 1) { PX_LOOP(1, 1) }
    else if (gs == 1 && os == -1) { PX_LOOP(1, -1) }
    else if (gs == -1 && os == -1) { PX_LOOP(-1, -1) }
    else { PX_LOOP(gs, os) }
}

static void write_run_px16(const uint16_t *src, unsigned npx, int swap)
{
    uint32_t total = (uint32_t)(p.wx2 - p.wx1 + 1) * (uint32_t)(p.wy2 - p.wy1 + 1);
    while (npx) {
        int x = p.x, y = p.y;
        int c = p.am_vert ? y : x, lo = p.am_vert ? p.wy1 : p.wx1, hi = p.am_vert ? p.wy2 : p.wx2;
        bool inc = p.am_vert ? p.inc_y : p.inc_x;
        unsigned run = inc ? (c <= hi ? (unsigned)(hi - c + 1) : 1) : (c >= lo ? (unsigned)(c - lo + 1) : 1);
        if (run > npx) run = npx;
        if (p.ram_px < total && run > total - p.ram_px) run = total - p.ram_px;
        if (!run) run = 1;
        int d = inc ? 1 : -1;
        int gs = p.am_vert ? d * W : d;
        int ox = p.inv_x ? W - 1 - x : x, oy = p.inv_y ? H - 1 - y : y;
        int os = p.am_vert ? (p.inv_y ? -d : d) * p.ostride : (p.inv_x ? -d : d);
        px_copy(&p.gram[y * W + x], gs, &p.out[oy * p.ostride + ox], os, src, run, swap, p.bgr);
        src += run;
        int ex = p.am_vert ? ox : ox + (p.inv_x ? -d : d) * ((int)run - 1);
        int ey = p.am_vert ? oy + (p.inv_y ? -d : d) * ((int)run - 1) : oy;
        int x0 = ox < ex ? ox : ex, x1 = (ox < ex ? ex : ox) + 1, y0 = oy < ey ? oy : ey, y1 = (oy < ey ? ey : oy) + 1;
        if (p.bx0 >= p.bx1) { p.bx0 = x0; p.bx1 = x1; p.by0 = y0; p.by1 = y1; }
        else {
            if (x0 < p.bx0) p.bx0 = x0;
            if (x1 > p.bx1) p.bx1 = x1;
            if (y0 < p.by0) p.by0 = y0;
            if (y1 > p.by1) p.by1 = y1;
        }
        st.pixels += run;
        npx -= run;
        if (!p.dirty) {
            p.dirty = true;
            if (p.flush_timer) htimer_mod_in(p.flush_timer, 50000000ull);
        }
        if (p.am_vert) p.y += d * ((int)run - 1);
        else p.x += d * ((int)run - 1);
        incr_px();
        p.ram_px += run;
        if (p.ram_px >= total) { p.ram_px = 0; lcd_flush(); }
    }
}

bool jbt_bus_write_px16(const uint16_t *px, unsigned npx, int swap)
{
    if (p.state != WR_RAM || p.fmt != PF_RGB565 || p.tmp_n || p.x < 0 || p.x >= W || p.y < 0 || p.y >= H)
        return false;
    /* bus_write1() side effects of data strobes in RAM mode: only last_cmd */
    p.last_cmd = false;
    if (npx) write_run_px16(px, npx, swap);
    return true;
}

void jbt_bus_write_n(bool cmd, const uint8_t *b, unsigned n)
{
    unsigned i = 0;
    if (!cmd && p.state == WR_RAM && p.fmt == PF_RGB565) {   /* GRAM stream (DMA frames): whole pixels directly */
        while (i < n && p.tmp_n) bus_write1(false, b[i++]);
        if (p.x >= 0 && p.x < W && p.y >= 0 && p.y < H) {
            unsigned np = (n - i) / 2;
            write_run_565(b + i, np);
            i += np * 2;
        }
        for (; i + 1 < n; i += 2) write_pixel((uint16_t)(b[i] << 8 | b[i + 1]));
        p.last_cmd = false;
    }
    for (; i < n; i++) bus_write1(cmd, b[i]);
}

void jbt_bus_read_begin(void) { p.tmp = 0; p.tmp_n = 0; p.rd_index = 0; }

uint8_t jbt_bus_read(bool cmd)
{
    st.reads++;
    if (p.state == WR_RAM && !cmd) {
        if (p.rd_dummy) { p.rd_dummy--; return 0; }
        if (p.tmp_n == 0) p.tmp = encode_px(p.gram[p.y * W + p.x]);
        uint8_t v = (uint8_t)(p.tmp >> ((p.bpp - p.tmp_n - 1) * 8));
        if (++p.tmp_n == p.bpp) { p.tmp = 0; p.tmp_n = 0; incr_px(); }
        return v;
    }
    unsigned idx = p.rd_index++;
    uint16_t v = 0;
    if (p.cur_cmd == R_OSC) {
        v = DEVICE_CODE;
        if (idx % 2 == 0) {
            st.id_reads++;
            if (st.id_reads == 1) LOGI("lcd", "jbt6k71: device code 0x%04x read", DEVICE_CODE);
        }
    } else if (p.cur_cmd < MAX_REGS) v = p.regs[p.cur_cmd];
    LOGT("lcd", "jbt6k71: read R%03x byte %u -> %04x", p.cur_cmd, idx, v);
    return (uint8_t)(v >> ((1 - idx % 2) * 8));
}

void jbt_reset(void)
{
    memset(p.regs, 0, sizeof p.regs);
    p.regs[R_DRIVER_OUT] = 0x27;
    p.regs[R_ENTRY] = 0x30;
    p.regs[R_DISP_CTRL] = 0x800;
    p.regs[R_HEND] = W - 1;
    p.regs[R_VEND] = H - 1;
    p.state = WR_NONE;
    p.nfifo = 0;
    p.cur_cmd = 0;
    p.cur_params = 0;
    p.last_cmd = false;
    p.fmt = -1;
    p.inv_x = p.inv_y = false;   /* force rerender on first update */
    p.bgr = true;
    update_state();
    p.x = 0; p.y = 0;
    p.wx1 = 0; p.wx2 = W - 1; p.wy1 = 0; p.wy2 = H - 1;
}

void lcd_flush(void)
{
    if (!p.dirty) return;
    p.dirty = false;
    if (p.flush_timer) htimer_stop(p.flush_timer);
    st.flushes++;
    push_dirty();
    static int crc_on = -1;
    if (crc_on < 0) { const char *e = getenv("EL71_LCD_CRC"); crc_on = e && *e == '1'; }
    if (crc_on) {   /* debug: frame checksums (before/after comparisons of the LCD path) */
        uint32_t h = 2166136261u;
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) h = (h ^ p.out[y * p.ostride + x]) * 16777619u;
        LOGI("lcd", "frame %llu crc %08x", (unsigned long long)st.flushes, h);
    }
    display_frame_done();
}

static int jbt_init(void)
{
    memset(p.gram, 0, sizeof p.gram);
    p.out = display_get()->pix;
    p.ostride = display_get()->stride;
    jbt_reset();
    p.dirty = false;
    display_t *d = display_get();
    d->dirty = (rect_t){ 0, 0, 0, 0 };
    p.flush_timer = htimer_new("lcd-flush", on_flush_timer, NULL);
    return 0;
}

/* sw45 diagnostics: display slot -> type index bytes (A8EA921C main, +1 sub; set by the display driver) and the
 * type table A0871AD0 (0x58 bytes per type: +0 index, +4 type id, +8 name).  The "wrong display type" errors of
 * the dispatchers A060B5xx..A060BDxx fire when the slot is not 1/2; logged here so a boot log shows the choice. */
static void log_display_type(void)
{
    const uint32_t idx_addr = 0xA8EA921Cu, table = 0xA0871AD0u;
    if (!mem_readable(idx_addr, 2) || !mem_readable(table, 4 * 0x58)) return;
    for (int slot = 0; slot < 2; slot++) {
        unsigned i = *(volatile uint8_t *)(uintptr_t)(idx_addr + slot);
        if (i >= 4) { LOGI("lcd", "display slot %d: type index %u (not in the sw45 table)", slot + 1, i); continue; }
        const char *name = (const char *)(uintptr_t)(table + i * 0x58 + 8);
        LOGI("lcd", "display slot %d: type index %u id 0x%02x \"%.24s\"", slot + 1, i,
             *(volatile uint32_t *)(uintptr_t)(table + i * 0x58 + 4), name);
    }
}

static void jbt_fini(void)
{
    log_display_type();
    LOGI("lcd", "jbt6k71: %llu cmds, %llu params, %llu pixels, %llu reads (ID %llu), %llu frames",
         (unsigned long long)st.cmds, (unsigned long long)st.params, (unsigned long long)st.pixels,
         (unsigned long long)st.reads, (unsigned long long)st.id_reads, (unsigned long long)st.flushes);
}

#include "dev.h"
EL71_DEVICE(jbt6k71, .init = jbt_init, .fini = jbt_fini, .prio = 60);
