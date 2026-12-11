/* sublcd.c — the Nokia 2780 outer display while EL71 runs (sublcd.h): the EL71's own screen scaled 2:1 (mirror,
 * default) or the runner's status screen (status).
 * Drawing: 128x160 RGB565 canvas, anti-aliased DejaVu fonts (sublcd_font.h, tools/gen-sublcd-font.py, 4-bit alpha),
 * vector icons.  Device: fb1 mmap + FBIOPAN_DISPLAY, FBIOBLANK on/off, sublcd-backlight. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <time.h>
#include <arpa/inet.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/fb.h>
#include "sublcd.h"
#include "sublcd_font.h"
#include "el71.h"
#include "ipc.h"
#include "log.h"
#include "timers.h"
#include "hwlink.h"
#include "mem.h"
#include "fb.h"
#include "display.h"
#include "msmfb.h"

int btuart_link_state(void);      /* dev/btuart.c: 0 off, 1 on, 2 ACL link up */

/* ------------------------------------------------------------------ drawing (pure) */
#define RGB(r, g, b) (uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
#define C_BG     RGB(0, 0, 0)
#define C_TEXT   RGB(255, 255, 255)
#define C_DIM    RGB(150, 150, 150)
#define C_ORANGE RGB(0xE8, 0x70, 0x1E)  /* the EL71 app colour */
#define C_GREEN  RGB(80, 210, 90)
#define C_RED    RGB(235, 60, 50)
#define C_YELLOW RGB(255, 215, 0)
#define C_BLUE   RGB(70, 150, 255)

static uint16_t blend(uint16_t d, uint16_t s, unsigned a)    /* a 0..15 */
{
    if (a >= 15) return s;
    if (!a) return d;
    unsigned r = ((d >> 11) * (15 - a) + (s >> 11) * a + 7) / 15;
    unsigned g = (((d >> 5) & 63) * (15 - a) + ((s >> 5) & 63) * a + 7) / 15;
    unsigned b = ((d & 31) * (15 - a) + (s & 31) * a + 7) / 15;
    return (uint16_t)(r << 11 | g << 5 | b);
}

static void px(uint16_t *buf, int x, int y, uint16_t c, unsigned a)
{
    if (x < 0 || y < 0 || x >= SUBLCD_W || y >= SUBLCD_H) return;
    buf[y * SUBLCD_W + x] = blend(buf[y * SUBLCD_W + x], c, a);
}

static void rect(uint16_t *buf, int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++) px(buf, i, j, c, 15);
}

static uint32_t utf8_next(const char **s)
{
    const uint8_t *p = (const uint8_t *)*s;
    uint32_t c = *p++;
    if (c >= 0xC0 && c < 0xE0 && (*p & 0xC0) == 0x80) c = (c & 0x1F) << 6 | (*p++ & 0x3F);
    else if (c >= 0xE0 && c < 0xF0 && (p[0] & 0xC0) == 0x80 && (p[1] & 0xC0) == 0x80) {
        c = (c & 0x0F) << 12 | (p[0] & 0x3F) << 6 | (p[1] & 0x3F);
        p += 2;
    }
    *s = (const char *)p;
    return c;
}

static const slf_glyph_t *glyph(const slf_font_t *f, uint32_t cp)
{
    for (unsigned i = 0; i < f->n; i++) if (f->g[i].cp == cp) return &f->g[i];
    for (unsigned i = 0; i < f->n; i++) if (f->g[i].cp == '?') return &f->g[i];
    return NULL;
}

int sublcd_text_width(int big, const char *s)
{
    const slf_font_t *f = big ? &slf_big : &slf_small;
    int w = 0;
    while (*s) { const slf_glyph_t *g = glyph(f, utf8_next(&s)); if (g) w += g->adv; }
    return w;
}

/* y = top of the line box; returns the advance */
static int text(uint16_t *buf, const slf_font_t *f, int x, int y, const char *s, uint16_t c)
{
    int x0 = x;
    while (*s) {
        const slf_glyph_t *g = glyph(f, utf8_next(&s));
        if (!g) continue;
        const uint8_t *a = slf_alpha + g->off;
        int stride = (g->w + 1) / 2;
        for (int j = 0; j < g->h; j++)
            for (int i = 0; i < g->w; i++) {
                unsigned v = a[j * stride + i / 2];
                px(buf, x + g->x + i, y + g->y + j, c, i & 1 ? v & 15 : v >> 4);
            }
        x += g->adv;
    }
    return x - x0;
}

static void text_c(uint16_t *buf, int big, int y, const char *s, uint16_t c)
{
    text(buf, big ? &slf_big : &slf_small, (SUBLCD_W - sublcd_text_width(big, s)) / 2, y, s, c);
}

/* anti-aliased line, 4x4 supersampled coverage of a disc of radius r swept along the segment (icons only) */
static void line(uint16_t *buf, float x0, float y0, float x1, float y1, float r, uint16_t c)
{
    int xa = (int)(x0 < x1 ? x0 : x1) - 2, xb = (int)(x0 > x1 ? x0 : x1) + 2;
    int ya = (int)(y0 < y1 ? y0 : y1) - 2, yb = (int)(y0 > y1 ? y0 : y1) + 2;
    float dx = x1 - x0, dy = y1 - y0, l2 = dx * dx + dy * dy;
    for (int y = ya; y <= yb; y++)
        for (int x = xa; x <= xb; x++) {
            int hit = 0;
            for (int sy = 0; sy < 4; sy++)
                for (int sx = 0; sx < 4; sx++) {
                    float fx = x + (sx + 0.5f) / 4, fy = y + (sy + 0.5f) / 4;
                    float t = l2 > 0 ? ((fx - x0) * dx + (fy - y0) * dy) / l2 : 0;
                    if (t < 0) t = 0;
                    if (t > 1) t = 1;
                    float ex = fx - (x0 + t * dx), ey = fy - (y0 + t * dy);
                    hit += ex * ex + ey * ey <= r * r;
                }
            if (hit) {
                unsigned a = (unsigned)(hit * 15 + 8) / 16;
                /* max with what is there already is not tracked: icons are drawn on the plain background */
                px(buf, x, y, c, a);
            }
        }
}

static void bt_icon(uint16_t *buf, int x, int y, int connected)   /* rune, 9x14 box at (x, y) */
{
    uint16_t c = connected ? C_BLUE : RGB(90, 120, 170);
    float cx = x + 4.5f, t = y + 1, b = y + 13, m = y + 7;
    line(buf, cx, t, cx, b, 0.7f, c);
    line(buf, cx, t, cx + 3.5f, t + 3, 0.7f, c);
    line(buf, cx + 3.5f, t + 3, x + 1, m + 3, 0.7f, c);
    line(buf, cx, b, cx + 3.5f, b - 3, 0.7f, c);
    line(buf, cx + 3.5f, b - 3, x + 1, m - 3, 0.7f, c);
    if (connected) {                                   /* dots on both sides = link up */
        rect(buf, x - 2, (int)m, 2, 2, c);
        rect(buf, x + 10, (int)m, 2, 2, c);
    }
}

static void batt_icon(uint16_t *buf, int x, int y, int pct, int chg)   /* 23x12 box incl. the nub */
{
    uint16_t frame = C_TEXT;
    rect(buf, x, y, 21, 1, frame); rect(buf, x, y + 11, 21, 1, frame);
    rect(buf, x, y, 1, 12, frame); rect(buf, x + 20, y, 1, 12, frame);
    rect(buf, x + 21, y + 3, 2, 6, frame);
    if (pct >= 0) {
        int w = (pct * 17 + 50) / 100;
        if (pct > 0 && w < 1) w = 1;
        uint16_t c = chg ? C_GREEN : pct <= 15 ? C_RED : pct <= 30 ? C_YELLOW : C_GREEN;
        rect(buf, x + 2, y + 2, w, 8, c);
    }
}

static void bolt_icon(uint16_t *buf, int x, int y)       /* charging, 8x13 box */
{
    line(buf, x + 6.5f, y + 0.5f, x + 1.5f, y + 7, 0.8f, C_YELLOW);
    line(buf, x + 1.5f, y + 7, x + 6.5f, y + 6, 0.8f, C_YELLOW);
    line(buf, x + 6.5f, y + 6, x + 1.5f, y + 12.5f, 0.8f, C_YELLOW);
}

static const char *const wday_ru[7] = { "вс", "пн", "вт", "ср", "чт", "пт", "сб" };
static const char *const mon_ru[12] = { "января", "февраля", "марта", "апреля", "мая", "июня", "июля", "августа",
                                         "сентября", "октября", "ноября", "декабря" };

void sublcd_render(uint16_t *buf, const sublcd_info_t *in)
{
    for (int i = 0; i < SUBLCD_W * SUBLCD_H; i++) buf[i] = C_BG;
    char s[48];
    /* top bar: Bluetooth left; charging bolt, battery % + icon right */
    int bx = SUBLCD_W - 4 - 23;
    batt_icon(buf, bx, 5, in->batt, in->chg);
    if (in->batt >= 0) {
        snprintf(s, sizeof s, "%d%%", in->batt);
        int w = sublcd_text_width(0, s);
        text(buf, &slf_small, bx - 3 - w, 3, s, C_TEXT);
        bx -= 3 + w;
    }
    if (in->chg) { bolt_icon(buf, bx - 10, 4); bx -= 11; }
    if (in->bt) bt_icon(buf, 6, 4, in->bt >= 2);
    rect(buf, 4, 22, SUBLCD_W - 8, 1, RGB(60, 60, 60));
    rect(buf, 4, 137, SUBLCD_W - 8, 1, RGB(60, 60, 60));
    text_c(buf, 0, 141, "EL71", C_ORANGE);
    /* clock (time zone not known yet: the firmware is still booting) */
    if (!in->known) { text_c(buf, 1, 38, "--:--", C_DIM); return; }
    snprintf(s, sizeof s, "%02d:%02d", in->hour % 100, in->min % 100);
    text_c(buf, 1, 38, s, C_TEXT);
    /* date: "пн, 7 декабря" */
    snprintf(s, sizeof s, "%s, %d %s", wday_ru[(unsigned)in->wday % 7], in->mday, mon_ru[(unsigned)in->mon % 12]);
    text_c(buf, 0, 96, s, C_DIM);
    /* charging line */
    if (in->chg) text_c(buf, 0, 118, in->batt >= 100 ? "Заряжено" : "Зарядка", C_GREEN);
}

/* EL71 frame (LCD_W x LCD_H = 240x320 RGB565) -> 120x160 by an exact 2x2 box filter (per-channel average, rounded),
 * centred in the 128x160 canvas with 4-pixel black bars left and right */
void sublcd_scale_el71(uint16_t *dst, const uint16_t *src)
{
    enum { OW = LCD_W / 2, OH = LCD_H / 2, X0 = (SUBLCD_W - OW) / 2 };
    _Static_assert(OW <= SUBLCD_W && OH == SUBLCD_H, "EL71 frame does not fit the outer screen 2:1");
    for (int y = 0; y < OH; y++) {
        uint16_t *o = dst + y * SUBLCD_W;
        const uint16_t *a = src + (2 * y) * LCD_W, *b = a + LCD_W;
        for (int x = 0; x < X0; x++) o[x] = 0;
        for (int x = OW + X0; x < SUBLCD_W; x++) o[x] = 0;
        o += X0;
        for (int x = 0; x < OW; x++, a += 2, b += 2) {
            unsigned p0 = a[0], p1 = a[1], p2 = b[0], p3 = b[1];
            unsigned r = ((p0 >> 11) + (p1 >> 11) + (p2 >> 11) + (p3 >> 11) + 2) >> 2;
            unsigned g = (((p0 >> 5) & 63) + ((p1 >> 5) & 63) + ((p2 >> 5) & 63) + ((p3 >> 5) & 63) + 2) >> 2;
            unsigned bl = ((p0 & 31) + (p1 & 31) + (p2 & 31) + (p3 & 31) + 2) >> 2;
            o[x] = (uint16_t)(r << 11 | g << 5 | bl);
        }
    }
}

/* ------------------------------------------------------------------ time zone = EL71's own setting */
/* The phone's kernel clock is UTC and KaiOS has no zone set (persist.sys.timezone empty, automatic zone without a
 * SIM), so "local time" is what the EL71 shows on its main screen: the runner's RTC is UTC and the firmware adds its
 * zone shift.  Replicates GetTimeZoneShift (A08D87B0) for the current zone GetCurrentTimeZone (A08D8812):
 *   zone   = u8 at A8DA7FE4+3 (>= 87 -> 33 = GMT); 86 = manual offset s8 at A8DA7FE4+6 in 15-min units (+-96)
 *   entry  = A0C2A290 + zone*540: +4 s32 standard minutes, +8 s32 DST minutes, +12 u8 phase, +16+4*i (i >= 1)
 *            u32 transition times (Unix seconds UTC, 0 = end); i = first with T[i] >= now; DST if |i-1-phase| odd.
 * TZ in the environment (glibc rules) overrides.  Returns 0 and the shift in minutes, -1 if not known yet (zone 0
 * = the firmware's settings not loaded yet, or the memory is not mapped: PC tests). */
#define FW_TZ_STATE 0xA8DA7FE4u
#define FW_TZ_TABLE 0xA0C2A290u
#define FW_TZ_ENTRY 540u

int fw_tz_shift(time_t now, int *min)
{
    if (!mem_readable(FW_TZ_STATE, 8)) return -1;
    const volatile uint8_t *st = (const volatile uint8_t *)(uintptr_t)FW_TZ_STATE;
    unsigned z = st[3];
    if (z == 0) return -1;
    if (z >= 87) z = 33;
    if (z == 86) {
        int v = (int8_t)st[6];
        *min = v > 96 || v < -96 ? 0 : v * 15;
        return 0;
    }
    uint32_t e = FW_TZ_TABLE + z * FW_TZ_ENTRY;
    if (!mem_readable(e, FW_TZ_ENTRY)) return -1;
    const volatile uint32_t *w = (const volatile uint32_t *)(uintptr_t)e;
    unsigned i = 1;
    while (i < (FW_TZ_ENTRY - 16) / 4 - 1 && w[4 + i] && w[4 + i] < (uint32_t)now) i++;
    int x = (int)i - 1 - (int)((const volatile uint8_t *)w)[12];
    if (x < 0) x = -x;
    *min = (int32_t)((x & 1) ? w[2] : w[1]);
    return 0;
}

/* ------------------------------------------------------------------ device + thread */
#define PS_DIR "/sys/class/power_supply/"
#define BL_DEF "/sys/class/leds/sublcd-backlight/"

static struct {
    int fd, blfd, wake[2];
    uint8_t *mem;
    size_t memlen;
    unsigned line, xres, yres, yoff;
    int bgr, rot, on_s, bl_on, bl0, blanked, lit, tz_env;
    int mirror, fps, bl_cur, bench;     /* mirror mode: frame limit, backlight value written last, EL71_SUBLCD_BENCH */
    volatile int exiting;
    volatile int flip_closed;
    volatile int ringing;                  /* EL71_GSM=hle: an incoming call rings: stay lit (sublcd_ring) */
    uint16_t canvas[SUBLCD_W * SUBLCD_H];
    uint16_t src[LCD_W * LCD_H];        /* mirror: EL71 frame snapshot */
    sublcd_info_t shown;
    uint64_t draws, wakes, pan_ns_max, pan_ns_sum, skipped, mirror_on_ns, mirror_t0;
    /* mirror: MSMFB_ATOMIC_COMMIT of a cached ION buffer (as fb.c for fb0): commit 0 = not tried, 1 = in use,
     * -1 = failed -> FBIOPAN_DISPLAY; rel = release fence of the last commit */
    int commit, ionfd, buffd, rel;
    uint8_t *cbuf;
    size_t cbuflen;
    uint64_t fence_timeouts;
} s = { .fd = -1, .blfd = -1, .wake = { -1, -1 }, .bl0 = -1, .bl_cur = -1, .ionfd = -1, .buffd = -1, .rel = -1 };

static int read_int(const char *path, int *v)
{
    char b[32];
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = read(fd, b, sizeof b - 1);
    close(fd);
    if (n <= 0) return -1;
    b[n] = 0;
    *v = atoi(b);
    return 0;
}

static int charger_online(void)
{
    int v, c = 0;
    if (!read_int(PS_DIR "usb/online", &v) && v) c = 1;
    if (!read_int(PS_DIR "ac/online", &v) && v) c = 1;
    return c;
}

static void bl_write(int v)
{
    if (s.blfd < 0) return;
    char b[16];
    int n = snprintf(b, sizeof b, "%d\n", v);
    if (pwrite(s.blfd, b, n, 0) != n) LOGW("sublcd", "backlight %d: %s", v, strerror(errno));
}

static void poke(char c)
{
    if (s.wake[1] >= 0) { ssize_t r = write(s.wake[1], &c, 1); (void)r; }
}

void sublcd_key(void) { poke('k'); }
/* GSM (gsm/gsmrr.c): an incoming call rings (1: on and kept on) / stopped ringing (0: normal timeout from now);
 * an incoming SMS wakes it like a key */
void sublcd_ring(int on) { s.ringing = on; poke('k'); }
void sublcd_sms(void) { poke('k'); }
void sublcd_flip(int closed) { s.flip_closed = closed; poke(closed ? 'c' : 'o'); }

static void gather(sublcd_info_t *in)
{
    time_t t = time(NULL);
    struct tm tm;
    int sh;
    in->known = 1;
    if (s.tz_env) localtime_r(&t, &tm);
    else if (!fw_tz_shift(t, &sh)) { t += (time_t)sh * 60; gmtime_r(&t, &tm); }
    else { in->known = 0; gmtime_r(&t, &tm); }
    in->hour = tm.tm_hour; in->min = tm.tm_min;
    in->wday = tm.tm_wday; in->mday = tm.tm_mday; in->mon = tm.tm_mon;
    if (read_int(PS_DIR "battery/capacity", &in->batt)) in->batt = -1;
    in->chg = charger_online();
    in->bt = btuart_link_state();
}

/* canvas (portrait 128x160) -> base (fb line stride), rotation 0/90/180/270 (EL71_SUBLCD_ROT), BGR if the fb says so */
static void convert(uint8_t *base)
{
    unsigned W = SUBLCD_W, H = SUBLCD_H;
    for (unsigned y = 0; y < s.yres; y++) {
        uint16_t *o = (uint16_t *)(base + (size_t)y * s.line);
        for (unsigned x = 0; x < s.xres; x++) {
            unsigned cx, cy;
            switch (s.rot) {
            case 90:  cx = y; cy = H - 1 - x; break;
            case 180: cx = W - 1 - x; cy = H - 1 - y; break;
            case 270: cx = W - 1 - y; cy = x; break;
            default:  cx = x; cy = y; break;
            }
            uint16_t p = cx < W && cy < H ? s.canvas[cy * W + cx] : 0;
            if (s.bgr) p = (uint16_t)((p >> 11) | (p & 0x07E0) | (p << 11));
            o[x] = p;
        }
    }
}

static void push(void)
{
    convert(s.mem + (size_t)s.yoff * s.line);
    struct fb_var_screeninfo v;
    if (ioctl(s.fd, FBIOGET_VSCREENINFO, &v) == 0) {
        v.xoffset = 0;
        v.yoffset = s.yoff;
        v.activate = FB_ACTIVATE_VBL;
        uint64_t t0 = host_now_ns();
        if (ioctl(s.fd, FBIOPAN_DISPLAY, &v)) LOGW("sublcd", "FBIOPAN_DISPLAY: %s", strerror(errno));
        uint64_t dt = host_now_ns() - t0;
        if (dt > s.pan_ns_max) s.pan_ns_max = dt;
        s.pan_ns_sum += dt;
    }
}

/* wait (<= ms) until the last commit's frame is on the panel */
static void fence_wait(int ms)
{
    if (s.rel < 0) return;
    struct pollfd p = { s.rel, POLLIN, 0 };
    int r;
    while ((r = poll(&p, 1, ms)) < 0 && errno == EINTR) { }
    if (r != 1) s.fence_timeouts++;
    close(s.rel);
    s.rel = -1;
}

static int commit(void)
{
    struct mdp_input_layer32 L;
    memset(&L, 0, sizeof L);
    L.alpha = 0xFF;
    L.blend_op = 1;                     /* BLEND_OP_OPAQUE */
    L.src_rect = (struct mdp_rect32){ 0, 0, s.xres, s.yres };
    L.dst_rect = (struct mdp_rect32){ 0, 0, s.xres, s.yres };
    L.buffer.width = s.line / 2;
    L.buffer.height = s.yres;
    L.buffer.format = MDP_RGB_565;
    L.buffer.planes[0] = (struct mdp_layer_plane32){ s.buffd, 0, s.line };
    L.buffer.plane_count = 1;
    L.buffer.fence = -1;
    struct mdp_layer_commit32 c;
    memset(&c, 0, sizeof c);
    c.version = MDP_COMMIT_VERSION_1_0;
    c.release_fence = c.retire_fence = -1;
    c.input_layers = (uint32_t)(uintptr_t)&L;
    c.input_layer_cnt = 1;
    uint64_t t0 = host_now_ns();
    if (ioctl(s.fd, MSMFB_ATOMIC_COMMIT, &c)) return -1;
    uint64_t dt = host_now_ns() - t0;
    if (dt > s.pan_ns_max) s.pan_ns_max = dt;
    s.pan_ns_sum += dt;
    if (c.retire_fence >= 0) close(c.retire_fence);
    if (s.rel >= 0) close(s.rel);
    s.rel = c.release_fence;
    if (s.rel >= 0) fcntl(s.rel, F_SETFD, FD_CLOEXEC);
    return 0;
}

/* ION buffer for the commit path (EL71_SUBLCD_PAN=1: never); 0 = ok */
static int commit_init(void)
{
    s.cbuflen = ((size_t)s.line * s.yres + 4095) & ~(size_t)4095;
    struct msm_ion_alloc ia = { (uint32_t)s.cbuflen, 4096, 1u << MSM_ION_SYSTEM_HEAP, MSM_ION_FLAG_CACHED, 0 };
    struct msm_ion_fd sh = { 0, -1 };
    s.ionfd = open("/dev/ion", O_RDONLY | O_CLOEXEC);
    if (s.ionfd < 0 || ioctl(s.ionfd, MSM_ION_IOC_ALLOC, &ia)) return -1;
    sh.handle = ia.handle;
    int r = ioctl(s.ionfd, MSM_ION_IOC_SHARE, &sh);
    struct msm_ion_handle h = { ia.handle };
    ioctl(s.ionfd, MSM_ION_IOC_FREE, &h);
    if (r || sh.fd < 0) return -1;
    s.buffd = sh.fd;
    fcntl(s.buffd, F_SETFD, FD_CLOEXEC);
    void *m = mmap(NULL, s.cbuflen, PROT_READ | PROT_WRITE, MAP_SHARED, s.buffd, 0);
    if (m == MAP_FAILED) return -1;
    s.cbuf = m;
    madvise(s.cbuf, s.cbuflen, MADV_DONTFORK);
    return 0;
}

static void commit_drop(const char *why)
{
    LOGW("sublcd", "mirror: commit path unavailable (%s: %s): using FBIOPAN_DISPLAY", why, strerror(errno));
    if (s.cbuf) munmap(s.cbuf, s.cbuflen);
    s.cbuf = NULL;
    if (s.buffd >= 0) close(s.buffd);
    if (s.ionfd >= 0) close(s.ionfd);
    s.buffd = s.ionfd = -1;
    s.commit = -1;
}

static void draw_canvas(void)
{
    if (s.mirror && s.commit == 0 && commit_init()) commit_drop("ION buffer");
    if (s.mirror && s.commit >= 0) {
        convert(s.cbuf);
        if (!commit()) {
            if (!s.commit) LOGI("sublcd", "mirror: frames via MSMFB_ATOMIC_COMMIT");
            s.commit = 1;
            memcpy(s.mem, s.cbuf, (size_t)s.line * s.yres);   /* fb1 memory = what is on the panel (read-backs) */
            s.draws++;
            return;
        }
        if (s.commit > 0) { LOGW("sublcd", "MSMFB_ATOMIC_COMMIT: %s", strerror(errno)); return; }
        commit_drop("first commit");
        s.yoff = s.yres;                                     /* the PAN below goes to buffer 0 */
    }
    s.yoff = s.yoff || s.memlen < (size_t)s.line * s.yres * 2 ? 0 : s.yres;   /* alternate the two buffers */
    push();
    s.draws++;
}

static void draw(const sublcd_info_t *in)
{
    sublcd_render(s.canvas, in);
    draw_canvas();
    s.shown = *in;
}


static void set_lit(int on, const char *why)
{
    if (on == s.lit || (on && s.exiting)) return;
    uint64_t t0 = host_now_ns();
    if (on) {
        /* the main panel (fb0) must be off before the outer one powers up: fb.h fb_outer_begin (shared SPI + switch) */
        fb_outer_begin(1);
        if (s.blanked) { int r = ioctl(s.fd, FBIOBLANK, FB_BLANK_UNBLANK); if (r) LOGW("sublcd", "unblank: %s", strerror(errno)); s.blanked = 0; }
        sublcd_info_t in;
        gather(&in);
        draw(&in);
        fb_outer_end(1);
        bl_write(s.bl_on);
        s.wakes++;
    } else {
        bl_write(0);
        fb_outer_begin(0);
        if (!s.blanked) { int r = ioctl(s.fd, FBIOBLANK, FB_BLANK_POWERDOWN); if (r) LOGW("sublcd", "blank: %s", strerror(errno)); s.blanked = 1; }
        fb_outer_end(0);
    }
    s.lit = on;
    LOGI("sublcd", "outer screen %s (%s, %.0f ms)", on ? "on" : "off", why, (host_now_ns() - t0) / 1e6);
}

static void *sublcd_thread(void *arg)
{
    (void)arg;
    uint64_t off_at = 0;
    int closed = hwlink_slider_closed(), chg = charger_online();
    s.flip_closed = closed;
    if (closed) { set_lit(1, "flip closed at start"); off_at = host_now_ns() + (uint64_t)s.on_s * 1000000000ull; }
    for (;;) {
        uint64_t now = host_now_ns();
        int to = -1;
        if (s.lit) {                               /* until the off time, at most to the next minute / 1 s checks */
            int64_t ms = (int64_t)(off_at - now) / 1000000 + 1;
            to = ms < 1000 ? (int)(ms < 1 ? 1 : ms) : 1000;
        } else if (closed) to = 1000;              /* closed and dark: charger plug check */
        else to = 2000;                            /* open: only re-check the slider pin (no evdev = no events) */
        struct pollfd p = { s.wake[0], POLLIN, 0 };
        char ev[16];
        int n = 0;
        if (poll(&p, 1, to) > 0) n = (int)read(s.wake[0], ev, sizeof ev);
        int key = 0;
        for (int i = 0; i < n; i++) key |= ev[i] == 'k';
        int now_closed = s.flip_closed;
        if (n <= 0) now_closed = hwlink_slider_closed();     /* poll path: pin set by evdev (or the scenario) */
        now = host_now_ns();
        uint64_t on_ns = (uint64_t)s.on_s * 1000000000ull;
        if (now_closed != closed) {
            closed = now_closed;
            s.flip_closed = closed;
            if (closed) { set_lit(1, "flip closed"); off_at = now + on_ns; }
            else set_lit(0, "flip open");
            continue;
        }
        if (!closed) continue;
        int c = charger_online();
        if (c != chg) {
            chg = c;
            if (!s.lit) set_lit(1, c ? "charger plugged" : "charger unplugged");
            off_at = now + on_ns;
        }
        if (key || s.ringing) {
            if (!s.lit) set_lit(1, s.ringing ? "incoming call" : "key");
            off_at = now + on_ns;
        }
        if (s.lit && now >= off_at) { set_lit(0, "timeout"); continue; }
        if (s.lit) {
            /* (the "beige outer screen" was the main panel's power-off running into our switch-on: fixed by the
             * order in fb_outer_begin, a redraw cannot wake a panel that got the sleep-in command) */
            sublcd_info_t in;
            gather(&in);
            if (memcmp(&in, &s.shown, sizeof in)) draw(&in);    /* minute, battery, charger, BT */
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ mirror mode */
static void mirror_bl(int v)
{
    if (v == s.bl_cur) return;
    bl_write(v);
    s.bl_cur = v;
}

/* the latest EL71 frame -> canvas; 1 if it differs from what is on the panel */
static int mirror_frame(uint32_t *seen)
{
    static uint16_t prev[SUBLCD_W * SUBLCD_H];
    *seen = ipc_snapshot(s.src);
    sublcd_scale_el71(s.canvas, s.src);
    if (!memcmp(prev, s.canvas, sizeof prev)) return 0;
    memcpy(prev, s.canvas, sizeof prev);
    return 1;
}

/* panel power for the mirror: on = unblank + the current frame (before the backlight); off = backlight 0 + powerdown.
 * Same order lock as the status screen (fb.h fb_outer_begin: fb0 closed before the outer panel powers up). */
static void mirror_power(int on, const char *why, uint32_t *seen)
{
    if (on == s.lit || (on && s.exiting)) return;
    uint64_t t0 = host_now_ns();
    if (on) {
        fb_outer_begin(1);
        if (s.blanked) { int r = ioctl(s.fd, FBIOBLANK, FB_BLANK_UNBLANK); if (r) LOGW("sublcd", "unblank: %s", strerror(errno)); s.blanked = 0; }
        mirror_frame(seen);
        draw_canvas();
        fence_wait(300);                     /* the frame is on the panel before the backlight comes on */
        fb_outer_end(1);
        s.wakes++;
        if (s.bench > 0) {                    /* EL71_SUBLCD_BENCH=N (tests): N back-to-back PANs, once */
            uint64_t b0 = host_now_ns(), m0 = s.pan_ns_max;
            for (int i = 0; i < s.bench; i++) draw_canvas();
            fence_wait(300);
            double dt = (host_now_ns() - b0) / 1e9;
            LOGI("sublcd", "mirror bench: %d frames in %.3f s = %.1f frames/s (max pan %.1f ms)", s.bench, dt,
                 s.bench / dt, s.pan_ns_max / 1e6);
            s.pan_ns_max = m0;
            s.bench = 0;
        }
        s.mirror_t0 = host_now_ns();
    } else {
        mirror_bl(0);
        fence_wait(300);                     /* last transfer done before the panel powers down */
        fb_outer_begin(0);
        if (!s.blanked) { int r = ioctl(s.fd, FBIOBLANK, FB_BLANK_POWERDOWN); if (r) LOGW("sublcd", "blank: %s", strerror(errno)); s.blanked = 1; }
        fb_outer_end(0);
        s.mirror_on_ns += host_now_ns() - s.mirror_t0;
    }
    s.lit = on;
    LOGI("sublcd", "mirror: outer screen %s (%s, %.0f ms)", on ? "on" : "off", why, (host_now_ns() - t0) / 1e6);
}

/* Flip closed: the outer panel shows the EL71 screen for EL71_SUBLCD_SEC (10) s, then backlight 0 + powerdown (our
 * own timer, as the status screen; the EL71's keylock on slider close is untouched).  Any key that reaches evdev
 * while closed (side/volume...; it also goes to the EL71) lights it again for the same time.  While lit, the frame
 * follows the EL71 (<= EL71_SUBLCD_FPS).  Flip open: off at once (fb0 waits for that in fb_panel_on). */
static void *mirror_thread(void *arg)
{
    (void)arg;
    uint64_t period = 1000000000ull / (unsigned)s.fps, on_ns = (uint64_t)s.on_s * 1000000000ull;
    uint64_t last_push = 0, off_at = 0;
    uint32_t seen = 0;
    int hw = hwlink_slider_closed(), closed = 0;
    s.flip_closed = hw;
    for (;;) {
        char ev[16];
        ssize_t n;
        int key = 0;
        while ((n = read(s.wake[0], ev, sizeof ev)) > 0)
            for (ssize_t i = 0; i < n; i++) key |= ev[i] == 'k';
        int h = hwlink_slider_closed();                      /* scenario / slider pin path */
        if (h != hw) { hw = h; s.flip_closed = h; }
        uint64_t now = host_now_ns();
        struct pollfd p = { s.wake[0], POLLIN, 0 };
        if (s.flip_closed != closed) {
            closed = s.flip_closed;
            if (closed) { off_at = now + on_ns; mirror_power(1, "flip closed", &seen); last_push = host_now_ns(); }
            else mirror_power(0, "flip open", &seen);
        }
        if (!closed) { poll(&p, 1, 1000); continue; }
        if (key || s.ringing) {
            off_at = now + on_ns;
            if (!s.lit) { mirror_power(1, s.ringing ? "incoming call" : "key", &seen); last_push = host_now_ns(); }
        }
        if (s.lit && now >= off_at) { mirror_power(0, "timeout", &seen); continue; }
        if (!s.lit) { poll(&p, 1, 1000); continue; }
        mirror_bl(s.bl_on);                                  /* after the first frame is on the panel */
        uint64_t left = off_at - now;
        if (last_push && now - last_push < period) {         /* frame limit; a flip/key event cuts the pause short */
            poll(&p, 1, (int)((period - (now - last_push)) / 1000000u) + 1);
            continue;
        }
        uint32_t f = ipc_wait_frame(seen, left < 100000000ull ? (int)(left / 1000000u) + 1 : 100);
        if (f != seen) fence_wait(300);                      /* previous frame on the panel: snapshot the newest */
        if (f == seen) continue;
        if (!s.flip_closed) continue;                        /* opened meanwhile: no transfer, power off first */
        if (!mirror_frame(&seen)) { s.skipped++; continue; }
        last_push = host_now_ns();
        draw_canvas();
    }
    return NULL;
}

static void sublcd_fini(void)
{
    /* KaiOS (restarted by the wrapper) owns the outer screen again: as with the flip open — dark, backlight at
     * its start value.  The panel stays powered down; KaiOS unblanks it itself when the flip closes. */
    s.exiting = 1;
    bl_write(s.bl0 >= 0 ? s.bl0 : 0);
    if (!s.blanked && s.fd >= 0) ioctl(s.fd, FBIOBLANK, FB_BLANK_POWERDOWN);
    if (s.mirror && s.lit) s.mirror_on_ns += host_now_ns() - s.mirror_t0;
    LOGI("sublcd", "%s: %llu draws via %s (avg call %.1f ms, max %.1f ms), %llu wake-ups, %llu unchanged frames skipped, "
         "on %.1f s (%.1f frames/s while on), %llu fence timeouts; backlight back to %d", s.mirror ? "mirror" : "status",
         (unsigned long long)s.draws, s.commit > 0 ? "MSMFB_ATOMIC_COMMIT" : "FBIOPAN_DISPLAY", s.draws ? s.pan_ns_sum / 1e6 / s.draws : 0.0, s.pan_ns_max / 1e6,
         (unsigned long long)s.wakes, (unsigned long long)s.skipped, s.mirror_on_ns / 1e9,
         s.mirror_on_ns ? s.draws / (s.mirror_on_ns / 1e9) : 0.0, (unsigned long long)s.fence_timeouts, s.bl0 >= 0 ? s.bl0 : 0);
}

void sublcd_init(void)
{
    const char *e = getenv("EL71_SUBLCD");
    if (e && (!strcmp(e, "0") || !strcmp(e, "off"))) { LOGI("sublcd", "outer screen: off (EL71_SUBLCD=%s)", e); return; }
    s.mirror = !(e && !strcmp(e, "status"));             /* "", "1", "mirror" (default) -> the EL71 screen */
    if (e && *e && strcmp(e, "status") && strcmp(e, "mirror") && strcmp(e, "1"))
        LOGW("sublcd", "EL71_SUBLCD=%s: unknown (status|mirror|0), using mirror", e);
    e = getenv("EL71_SUBLCD_FPS");
    s.fps = e && atoi(e) > 0 ? atoi(e) : 15;
    if (s.fps > 60) s.fps = 60;
    e = getenv("EL71_SUBLCD_PAN");
    if (e && atoi(e) > 0) s.commit = -1;
    e = getenv("EL71_SUBLCD_BENCH");
    s.bench = e ? atoi(e) : 0;
    const char *tz = getenv("TZ");
    s.tz_env = tz && *tz;
    if (s.tz_env) tzset();
    const char *dev = getenv("EL71_SUBLCD_DEV");
    if (!dev || !*dev) dev = "/dev/graphics/fb1";
    e = getenv("EL71_SUBLCD_SEC");
    s.on_s = e && atoi(e) > 0 ? atoi(e) : 10;
    e = getenv("EL71_SUBLCD_ROT");
    s.rot = e ? atoi(e) : 0;
    if (s.rot != 0 && s.rot != 90 && s.rot != 180 && s.rot != 270) s.rot = 0;
    s.fd = open(dev, O_RDWR | O_CLOEXEC);
    if (s.fd < 0) { LOGW("sublcd", "%s: %s: no outer screen", dev, strerror(errno)); return; }
    struct fb_var_screeninfo v;
    struct fb_fix_screeninfo fix;
    if (ioctl(s.fd, FBIOGET_VSCREENINFO, &v) || ioctl(s.fd, FBIOGET_FSCREENINFO, &fix) || v.bits_per_pixel != 16) {
        LOGW("sublcd", "%s: not a 16 bpp fb (%s)", dev, strerror(errno));
        close(s.fd); s.fd = -1;
        return;
    }
    s.xres = v.xres; s.yres = v.yres;
    s.line = fix.line_length ? fix.line_length : v.xres * 2;
    s.bgr = v.red.offset == 0 && v.blue.offset == 11;
    s.memlen = fix.smem_len;
    if ((s.rot % 180 ? s.yres : s.xres) > 2 * SUBLCD_W || s.memlen < (size_t)s.line * s.yres) {
        LOGW("sublcd", "%s: unexpected geometry %ux%u line %u smem %zu", dev, s.xres, s.yres, s.line, s.memlen);
        close(s.fd); s.fd = -1;
        return;
    }
    s.mem = mmap(NULL, s.memlen, PROT_READ | PROT_WRITE, MAP_SHARED, s.fd, 0);
    if (s.mem == MAP_FAILED) { LOGW("sublcd", "mmap %s: %s", dev, strerror(errno)); close(s.fd); s.fd = -1; return; }
    const char *bl = getenv("EL71_SUBLCD_BLPATH");
    if (!bl || !*bl) bl = BL_DEF "brightness";
    s.blfd = open(bl, O_RDWR | O_CLOEXEC);
    int max = 255;
    read_int(BL_DEF "max_brightness", &max);
    if (s.blfd >= 0) { char b[16] = { 0 }; if (pread(s.blfd, b, sizeof b - 1, 0) > 0) s.bl0 = atoi(b); }
    e = getenv("EL71_SUBLCD_BL");
    s.bl_on = e && atoi(e) > 0 ? atoi(e) : max > 0 ? (max * 6 + 5) / 10 : 150;
    if (s.bl_on > max && max > 0) s.bl_on = max;
    s.lit = 1;                                         /* force the first set_lit(0) to blank + light off */
    s.blanked = 0;
    set_lit(0, "start");
    if (pipe2(s.wake, O_CLOEXEC | O_NONBLOCK)) { LOGW("sublcd", "pipe: %s", strerror(errno)); return; }
    at_exit_hook(sublcd_fini);
    if (ipc_spawn("sublcd", s.mirror ? mirror_thread : sublcd_thread, NULL)) { LOGW("sublcd", "cannot start thread"); return; }
    LOGI("sublcd", "%s \"%.16s\": %ux%u virt %ux%u line %u %s, rot %d; backlight %s (start %d, on %d of %d); %s",
         dev, fix.id, v.xres, v.yres, v.xres_virtual, v.yres_virtual, s.line, s.bgr ? "BGR565" : "RGB565", s.rot,
         s.blfd >= 0 ? bl : "-", s.bl0, s.bl_on, max, s.mirror ? "mode mirror (EL71 screen 2:1)" : "mode status");
    if (s.mirror) LOGI("sublcd", "mirror: <= %d frames/s, %d s per wake-up", s.fps, s.on_s);
    else LOGI("sublcd", "status: %d s per wake-up; time zone %s", s.on_s, s.tz_env ? tz : "of the EL71 (its settings)");
}
