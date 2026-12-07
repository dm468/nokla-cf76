/* fb.c — M2-T4 Linux framebuffer backend (fb.h): EL71 shadow frame -> /dev/graphics/fb0 of the Nokia 2780,
 * backlight from the PMIC light registers.  Facts used (research/F2-screen.md): fb0 st7789 240x320 RGB565,
 * stride 512 bytes, panel on while fb0 is open, FBIOPAN_DISPLAY synchronous ~85 ms per full frame, no partial
 * update, smem not touched by anyone else while b2g/composer are stopped. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/fb.h>
#include "fb.h"
#include "ipc.h"
#include "display.h"
#include "sysregs.h"
#include "timers.h"
#include "log.h"
#include "hwlink.h"

const char *fb_opt_dev;
const char *fb_opt_bl = "/sys/class/leds/lcd-backlight/brightness";
/* keypad LEDs of the Nokia: follow the display backlight (on while the firmware keeps the display lit, off when it
 * dims it to 0 or the flip is closed); value when on = what KaiOS left there (usually 40), 40 if it was 0 */
static const char *kbl_path = "/sys/class/leds/button-backlight/brightness";
int fb_opt_bl_max = 210;
int fb_opt_bl_min;
int fb_opt_hz = 10;
int fb_opt_rot;

/* PMIC D1094xx light block (pmb887x-emu gen/peripheral/pmic/D1094XX.h) */
#define PM_LIGHT_PWM1     0x12
#define PM_LIGHT_PWM2     0x13
#define PM_LIGHT_CONTROL  0x14
#define LC_PWM1_EN        (1u << 3)
#define LC_MASTER_EN      (1u << 5)
#define PWM_FULL          80
#define PWM_DEFAULT       0x40          /* what the firmware programs for the display at boot */

static struct {
    int fd, blfd, kblfd, kbl_on, kbl_set;
    uint8_t *mem;
    size_t memlen;
    unsigned line;                      /* bytes per line */
    int bgr;                            /* red at bit 0 */
    struct fb_var_screeninfo var;
    uint16_t cur[LCD_W * LCD_H], last[LCD_W * LCD_H];
    volatile int bl_want;               /* written by thread F (PMIC hook), applied by thread fb */
    int bl_set;
    /* stats (thread fb only) */
    uint64_t pushes, skipped, pan_ns_sum, pan_ns_max, pan_err, bl_changes;
} fb = { .fd = -1, .blfd = -1, .bl_set = -1, .kblfd = -1, .kbl_set = -1 };

/* the last PUSH_LOG pushes (frame number, time, crc32 of the 240x320 RGB565 LE frame), dumped at exit so that
 * fb0 read-backs can be matched to the exact frame that was on the panel (tools/fb-compare.py) */
#define PUSH_LOG 512
static struct push_rec { uint32_t n, frame, ms, crc; } push_log[PUSH_LOG];
static uint32_t crc_tab[256];

static uint32_t crc32_buf(const void *p, size_t n)
{
    if (!crc_tab[1])
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            crc_tab[i] = c;
        }
    uint32_t c = 0xFFFFFFFFu;
    for (const uint8_t *b = p; n--; b++) c = crc_tab[(c ^ *b) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

int fb_bl_from_pmic(uint8_t ctl, uint8_t pwm, int bl_max)
{
    if (!(ctl & LC_MASTER_EN) || !(ctl & LC_PWM1_EN)) return 0;
    unsigned lvl = pwm & 0x7F;
    if (lvl > PWM_FULL) lvl = PWM_FULL;
    int v = (int)((lvl * (unsigned)bl_max + PWM_FULL / 2) / PWM_FULL);
    if (lvl && !v) v = 1;
    return v > 255 ? 255 : v;
}

static void pmic_light(uint8_t reg, uint8_t val)
{
    if (reg != PM_LIGHT_PWM1 && reg != PM_LIGHT_PWM2 && reg != PM_LIGHT_CONTROL) return;
    int v = fb_bl_from_pmic(pmic_reg(PM_LIGHT_CONTROL), pmic_reg(PM_LIGHT_PWM1), fb_opt_bl_max);
    if (v < fb_opt_bl_min) v = fb_opt_bl_min;
    LOGD("fb", "pmic light %02x <- %02x: ctl %02x pwm1 %02x pwm2 %02x -> backlight %d", reg, val,
         pmic_reg(PM_LIGHT_CONTROL), pmic_reg(PM_LIGHT_PWM1), pmic_reg(PM_LIGHT_PWM2), v);
    fb.bl_want = v;
}

static int fb_blanked;                  /* flip closed: panel powered down (FBIOBLANK), backlight 0 */
static int bl_hold;                     /* panel just powered up: backlight stays 0 until our frame is on it */

static void kbl_apply(int on)
{
    int v = on ? fb.kbl_on : 0;
    if (fb.kblfd < 0 || v == fb.kbl_set) return;
    char b[16];
    int n = snprintf(b, sizeof b, "%d\n", v);
    if (pwrite(fb.kblfd, b, n, 0) != n) LOGW("fb", "keypad light write %d: %s", v, strerror(errno));
    fb.kbl_set = v;
}

static void bl_apply(void)
{
    int v = fb_blanked || bl_hold ? 0 : fb.bl_want;
    kbl_apply(v > 0);
    if (fb.blfd < 0 || v == fb.bl_set) return;
    char b[16];
    int n = snprintf(b, sizeof b, "%d\n", v);
    if (pwrite(fb.blfd, b, n, 0) != n) LOGW("fb", "backlight write %d: %s", v, strerror(errno));
    else LOGI("fb", "backlight %d", v);
    fb.bl_set = v;
    fb.bl_changes++;
}

static void to_fb(const uint16_t *src)
{
    for (int y = 0; y < LCD_H; y++) {
        uint16_t *o = (uint16_t *)(fb.mem + (size_t)y * fb.line);
        const uint16_t *s = fb_opt_rot == 180 ? src + (LCD_H - 1 - y) * LCD_W : src + y * LCD_W;
        if (fb_opt_rot != 180 && !fb.bgr) { memcpy(o, s, LCD_W * 2); continue; }
        for (int x = 0; x < LCD_W; x++) {
            uint16_t p = fb_opt_rot == 180 ? s[LCD_W - 1 - x] : s[x];
            if (fb.bgr) p = (uint16_t)((p >> 11) | (p & 0x07E0) | (p << 11));
            o[x] = p;
        }
    }
}

static int pan(void)
{
    struct fb_var_screeninfo v = fb.var;
    v.xoffset = 0;
    v.yoffset = 0;
    v.activate = FB_ACTIVATE_VBL;
    uint64_t t0 = host_now_ns();
    int r = ioctl(fb.fd, FBIOPAN_DISPLAY, &v);
    uint64_t dt = host_now_ns() - t0;
    if (r) {
        if (fb.pan_err++ < 5) LOGW("fb", "FBIOPAN_DISPLAY: %s", strerror(errno));
        return -1;
    }
    fb.pan_ns_sum += dt;
    if (dt > fb.pan_ns_max) fb.pan_ns_max = dt;
    return 0;
}

/* Flip closed / opened: the panel is powered down by closing fb0 and up by opening it again, NOT by FBIOBLANK.
 * FBIOBLANK(UNBLANK) (fb_blank -> FB_EVENT_BLANK) starts the kernel's panel "ESD" check (mdss_dsi_status:
 * "fb_event_callback : ESD thread starting"), which then reads a status register of the SPI panel every 5 s.  That
 * read races with our frame transfers (a PAN keeps the SPI bus busy ~85 ms): it returns garbage (0x08/0x20/0xdc
 * instead of 0x9c), and the driver "recovers" (mdss_spi_esd_recovery: panel reset + init sequence) in the middle of
 * the session -> the screen flickers / shows a stale picture.  Seen on the phone: 5-11 false resets per ~2.5 min of
 * animation after one flip close/open, none without one; dsi_status_disable=1 is ignored by this SPI driver.
 * open()/close() power the panel without a blank event (mdss_spi_display_on/off, as at the session start and end), so
 * the check never starts.  (FBIOBLANK(POWERDOWN) + re-open does not work: open then leaves the panel off, PAN EPERM.)
 * Thread fb only (fb.fd / fb.mem are used nowhere else after fb_init). */
/* panel power arbitration with sublcd.c (fb.h fb_outer_begin): main_on = fb0 open, outer_on = fb1 unblanked */
static pthread_mutex_t pw_mx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t pw_cv = PTHREAD_COND_INITIALIZER;
static int main_on, outer_on;

/* wait (pw_mx held) until *flag is 0, at most ms; returns the ms waited, -1 on timeout */
static int pw_wait_clear(const int *flag, int ms)
{
    uint64_t t0 = host_now_ns(), end = t0 + (uint64_t)ms * 1000000ull;
    while (*flag) {
        uint64_t now = host_now_ns();
        if (now >= end) return -1;
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        uint64_t d = end - now > 50000000ull ? 50000000ull : end - now;   /* re-check at least every 50 ms */
        ts.tv_nsec += (long)d;
        while (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
        pthread_cond_timedwait(&pw_cv, &pw_mx, &ts);
    }
    return (int)((host_now_ns() - t0) / 1000000u);
}

void fb_outer_begin(int on)
{
    pthread_mutex_lock(&pw_mx);
    if (!on || !main_on) return;
    int w = pw_wait_clear(&main_on, 1500);
    if (w < 0) LOGW("fb", "outer panel on: fb0 still open after 1.5 s, going on anyway");
    else LOGI("fb", "outer panel on: waited %d ms for the main panel to go off", w);
}

void fb_outer_end(int now_on)
{
    outer_on = now_on;
    pthread_cond_broadcast(&pw_cv);
    pthread_mutex_unlock(&pw_mx);
}

static void fb_panel_off(void)
{
    if (fb.mem) munmap(fb.mem, fb.memlen);
    fb.mem = NULL;
    pthread_mutex_lock(&pw_mx);
    if (fb.fd >= 0) close(fb.fd);       /* last fd on fb0 (KaiOS stopped): mdss_spi_display_off, backlight -> 0 */
    fb.fd = -1;
    main_on = 0;
    pthread_cond_broadcast(&pw_cv);
    pthread_mutex_unlock(&pw_mx);
    fb.bl_set = -1;                     /* the driver touched the backlight: write it again */
}

static int fb_panel_on(void)
{
    uint64_t t0 = host_now_ns();
    pthread_mutex_lock(&pw_mx);
    int w = pw_wait_clear(&outer_on, 1500);  /* the outer panel must be off first (fb.h fb_outer_begin) */
    if (w < 0) LOGW("fb", "flip open: outer panel still on after 1.5 s, opening fb0 anyway");
    fb.fd = open(fb_opt_dev, O_RDWR | O_CLOEXEC);  /* first open: mdss_spi_display_on (~160 ms) */
    main_on = fb.fd >= 0;
    pthread_mutex_unlock(&pw_mx);
    if (fb.fd < 0) { LOGW("fb", "re-open %s: %s", fb_opt_dev, strerror(errno)); return -1; }
    void *m = mmap(NULL, fb.memlen, PROT_READ | PROT_WRITE, MAP_SHARED, fb.fd, 0);
    if (m == MAP_FAILED) {
        LOGW("fb", "re-mmap %s: %s", fb_opt_dev, strerror(errno));
        close(fb.fd); fb.fd = -1;
        return -1;
    }
    fb.mem = m;
    if (madvise(fb.mem, fb.memlen, MADV_DONTFORK)) LOGW("fb", "madvise DONTFORK: %s", strerror(errno));
    fb.bl_set = -1;
    LOGI("fb", "flip open: panel on (open %s, %.0f ms%s)", fb_opt_dev, (host_now_ns() - t0) / 1e6,
         w > 0 ? ", waited for the outer panel" : "");
    return 0;
}

static void sleep_ns(uint64_t ns)
{
    struct timespec ts = { (time_t)(ns / 1000000000ull), (long)(ns % 1000000000ull) };
    while (nanosleep(&ts, &ts) && errno == EINTR) { }
}

static uint64_t fb_t0;

static void *fb_thread(void *arg)
{
    (void)arg;
    uint64_t period = 1000000000ull / (unsigned)(fb_opt_hz > 0 ? fb_opt_hz : 10), last_push = 0;
    uint32_t seen = 0;
    int have_last = 0;
    for (;;) {
        int closed = hwlink_slider_closed();          /* battery+HW: flip closed -> Nokia panel off */
        if (closed != fb_blanked || (!closed && fb.fd < 0)) {
            fb_blanked = closed;
            if (closed) {
                bl_apply();                           /* light off first, then the panel */
                uint64_t t0 = host_now_ns();
                fb_panel_off();
                LOGI("fb", "flip closed: panel off (close fb0, %.0f ms)", (host_now_ns() - t0) / 1e6);
            } else if (fb.fd < 0 && fb_panel_on()) {
                sleep_ns(500000000ull);               /* retry in the next round */
                continue;
            }
            have_last = 0;                            /* repaint on power-up */
            bl_hold = 1;                              /* panel content undefined until our PAN: stay dark */
        }
        bl_apply();
        uint32_t n = ipc_wait_frame(seen, 200);
        if (fb_blanked) { seen = n; continue; }
        if (n == seen && have_last) continue;
        uint64_t now = host_now_ns();
        if (last_push && now - last_push < period) sleep_ns(period - (now - last_push));
        seen = ipc_snapshot(fb.cur);                     /* latest frame after the pause (frames coalesce) */
        if (have_last && !memcmp(fb.cur, fb.last, sizeof fb.cur)) { fb.skipped++; continue; }
        to_fb(fb.cur);
        last_push = host_now_ns();
        if (pan() == 0) {
            memcpy(fb.last, fb.cur, sizeof fb.cur);
            have_last = 1;
            if (bl_hold) { bl_hold = 0; bl_apply(); }  /* our frame is on the panel: light on */
            push_log[fb.pushes % PUSH_LOG] = (struct push_rec){ (uint32_t)fb.pushes + 1, seen,
                (uint32_t)((last_push - fb_t0) / 1000000u), crc32_buf(fb.cur, sizeof fb.cur) };
            if (fb.pushes++ == 0) LOGI("fb", "first frame on %s (frame %u)", fb_opt_dev, seen);
        }
    }
    return NULL;
}

static void fb_fini(void)
{
    uint64_t first = fb.pushes > PUSH_LOG ? fb.pushes - PUSH_LOG : 0;
    for (uint64_t i = first; i < fb.pushes; i++) {
        const struct push_rec *p = &push_log[i % PUSH_LOG];
        LOGI("fb", "push %u frame %u fb+%u.%03u s crc=%08x", p->n, p->frame, p->ms / 1000, p->ms % 1000, p->crc);
    }
    LOGI("fb", "%llu pushes (avg %.1f ms, max %.1f ms), %llu unchanged frames skipped, %llu pan errors, "
         "%llu backlight changes (last %d)", (unsigned long long)fb.pushes,
         fb.pushes ? fb.pan_ns_sum / 1e6 / fb.pushes : 0.0, fb.pan_ns_max / 1e6, (unsigned long long)fb.skipped,
         (unsigned long long)fb.pan_err, (unsigned long long)fb.bl_changes, fb.bl_set);
    kbl_apply(1);                       /* back to KaiOS's value (KaiOS manages it again from here) */
    /* fd stays open until _exit: the last close powers the panel off (mdss_spi); the wrapper restarts KaiOS */
}

void fb_init(void)
{
    if (!fb_opt_dev) return;
    if (fb_opt_rot != 0 && fb_opt_rot != 180) die("fb: --fb-rot must be 0 or 180");
    uint64_t t0 = host_now_ns();
    fb_t0 = t0;
    fb.fd = open(fb_opt_dev, O_RDWR | O_CLOEXEC);
    if (fb.fd < 0) die("fb: open %s: %s", fb_opt_dev, strerror(errno));
    main_on = 1;                        /* sublcd starts later (main.c): no lock needed yet */
    uint64_t t_open = host_now_ns() - t0;
    struct fb_fix_screeninfo fix;
    if (ioctl(fb.fd, FBIOGET_VSCREENINFO, &fb.var) || ioctl(fb.fd, FBIOGET_FSCREENINFO, &fix))
        die("fb: %s: screeninfo: %s", fb_opt_dev, strerror(errno));
    LOGI("fb", "%s \"%.16s\": %ux%u virt %ux%u %u bpp, line %u, smem %u, r%u/%u g%u/%u b%u/%u, open %.0f ms",
         fb_opt_dev, fix.id, fb.var.xres, fb.var.yres, fb.var.xres_virtual, fb.var.yres_virtual,
         fb.var.bits_per_pixel, fix.line_length, fix.smem_len, fb.var.red.offset, fb.var.red.length,
         fb.var.green.offset, fb.var.green.length, fb.var.blue.offset, fb.var.blue.length, t_open / 1e6);
    if (fb.var.xres != LCD_W || fb.var.yres != LCD_H || fb.var.bits_per_pixel != 16)
        die("fb: %s is %ux%u/%u bpp, need %dx%d RGB565", fb_opt_dev, fb.var.xres, fb.var.yres,
            fb.var.bits_per_pixel, LCD_W, LCD_H);
    fb.line = fix.line_length ? fix.line_length : LCD_W * 2;
    fb.bgr = fb.var.red.offset == 0 && fb.var.blue.offset == 11;
    fb.memlen = fix.smem_len ? fix.smem_len : (size_t)fb.line * fb.var.yres_virtual;
    if (fb.memlen < (size_t)fb.line * LCD_H) die("fb: smem %zu too small", fb.memlen);
    fb.mem = mmap(NULL, fb.memlen, PROT_READ | PROT_WRITE, MAP_SHARED, fb.fd, 0);
    if (fb.mem == MAP_FAILED) die("fb: mmap %s: %s", fb_opt_dev, strerror(errno));
    /* forked helpers (camera launcher dev/camera.c, which closes its fds but keeps the mappings) must not inherit the
     * mapping: it pins the fb0 file, so our close() at flip-closed would not power the panel off (fb_panel_off) */
    if (madvise(fb.mem, fb.memlen, MADV_DONTFORK)) LOGW("fb", "madvise DONTFORK: %s", strerror(errno));

    /* black first frame: the panel content after power-on is undefined */
    memset(fb.mem, 0, (size_t)fb.line * LCD_H);
    pan();

    if (fb_opt_bl && *fb_opt_bl) {
        fb.blfd = open(fb_opt_bl, O_WRONLY | O_CLOEXEC);
        if (fb.blfd < 0) LOGW("fb", "backlight %s: %s (left as is)", fb_opt_bl, strerror(errno));
    }
    if (fb.blfd >= 0) {
        fb.kblfd = open(kbl_path, O_RDWR | O_CLOEXEC);
        char b[16] = { 0 };
        if (fb.kblfd >= 0 && pread(fb.kblfd, b, sizeof b - 1, 0) > 0) fb.kbl_on = atoi(b);
        if (fb.kbl_on <= 0) fb.kbl_on = 40;
    }
    fb.bl_want = fb_bl_from_pmic(LC_MASTER_EN | LC_PWM1_EN, PWM_DEFAULT, fb_opt_bl_max);
    bl_apply();
    pmic_write_hook = pmic_light;
    at_exit_hook(fb_fini);
    if (ipc_spawn("fb", fb_thread, NULL)) die("fb: cannot start thread");
    LOGI("fb", "backend on %s: <= %d Hz, rot %d, %s, backlight %s (max %d, min %d)", fb_opt_dev, fb_opt_hz,
         fb_opt_rot, fb.bgr ? "BGR565" : "RGB565", fb.blfd >= 0 ? fb_opt_bl : "-", fb_opt_bl_max, fb_opt_bl_min);
}
