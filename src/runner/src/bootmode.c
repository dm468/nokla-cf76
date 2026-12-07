/* bootmode.c — "Режим прошивки": BROM serial boot + Chaos loader protocol over TCP on the working copy (bootmode.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <unistd.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <linux/fb.h>
#include <linux/input.h>
#include "bootmode.h"
#include "flashview.h"
#include "flash.h"
#include "fb.h"
#include "evdev.h"
#include "timers.h"
#include "log.h"
#include "bootfont.h"

const char *bootmode_opt;

#define W 240
#define H 320
#define BLK FLASH_BLOCK_SIZE
#define MS 1000000ull
#define RED_HOLD_NS (1000 * MS)          /* red key held this long = exit to KaiOS */

/* events returned by get() and the session steps instead of a byte */
enum { EV_DISC = -1, EV_POWER = -2, EV_OFF = -3, EV_QUIT = -4 };

static int wfd = -1, lfd = -1, cfd = -1;
static int kfd[8], nk;
static int exit_req, power_req, off_req;
static volatile sig_atomic_t sig_power, sig_off;
static unsigned port;

/* power key ("включить EL71"): EL71_BOOT_KEY = green (default, KEY_SEND) | red | ok | auto (no key: every connection
 * starts at the BROM at once, the old behaviour) | a Linux key code */
static int boot_key = KEY_SEND, boot_auto;
static const char *boot_key_acc = "зелёную кнопку", *boot_key_nom = "Зелёная";
static uint64_t red_down;                /* ns when the red key went down, 0 = not held */
static int powered;                      /* 0 = EL71 "off" (bytes ignored), 1 = on (BROM / loader) */

static bool is_red(int code) { return code == KEY_POWER || code == KEY_END; }

/* ---------------- status screen ---------------- */
static uint16_t scr[W * H];
static struct { int fd; uint8_t *mem; size_t len; unsigned line; int bgr; struct fb_var_screeninfo var; } fb = { .fd = -1 };
static const char *raw_path;
static char st_state[64] = "Выключен", st_detail[64] = "";
static uint16_t st_color = 0xFFE0;
static uint64_t rd_bytes, wr_bytes, wr_blocks, t_draw;
static int sessions, conns, dirty_screen = 1;

#define RGB(r, g, b) (uint16_t)(((r) >> 3) << 11 | ((g) >> 2) << 5 | ((b) >> 3))
#define YELLOW RGB(255, 255, 0)
#define GREEN RGB(0, 255, 0)

static int glyph_index(uint32_t cp)
{
    for (unsigned i = 0; i < sizeof bootfont_cp / sizeof bootfont_cp[0]; i++) if (bootfont_cp[i] == cp) return i;
    return '?' - 0x20;
}

static int draw_text(int x, int y, const char *s, uint16_t col, int sc)
{
    const unsigned char *p = (const unsigned char *)s;
    while (*p) {
        uint32_t cp = *p++;
        if (cp >= 0xC0 && (*p & 0xC0) == 0x80) {            /* 2-byte UTF-8 (Cyrillic, «») */
            cp = (cp & 0x1F) << 6 | (*p++ & 0x3F);
        }
        if (cp == 0xAB || cp == 0xBB) cp = '"';
        if (cp == 0x2014) cp = '-';
        const uint8_t *g = bootfont_bits[glyph_index(cp)];
        for (int r = 0; r < 16; r++)
            for (int c = 0; c < 8; c++)
                if (g[r] & (0x80 >> c))
                    for (int dy = 0; dy < sc; dy++)
                        for (int dx = 0; dx < sc; dx++) {
                            int X = x + c * sc + dx, Y = y + r * sc + dy;
                            if (X >= 0 && X < W && Y >= 0 && Y < H) scr[Y * W + X] = col;
                        }
        x += 8 * sc;
    }
    return x;
}

static void fill(int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h && j < H; j++) for (int i = x; i < x + w && i < W; i++) scr[j * W + i] = c;
}

static void present(void)
{
    if (fb.fd >= 0) {
        for (int y = 0; y < H; y++) {
            uint16_t *o = (uint16_t *)(fb.mem + (size_t)y * fb.line);
            for (int x = 0; x < W; x++) {
                uint16_t p = scr[y * W + x];
                o[x] = fb.bgr ? (uint16_t)((p >> 11) | (p & 0x07E0) | (p << 11)) : p;
            }
        }
        struct fb_var_screeninfo v = fb.var;
        v.xoffset = v.yoffset = 0;
        v.activate = FB_ACTIVATE_VBL;
        if (ioctl(fb.fd, FBIOPAN_DISPLAY, &v)) LOGW("boot", "FBIOPAN_DISPLAY: %s", strerror(errno));
    }
    if (raw_path) {
        int f = open(raw_path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (f >= 0) { if (write(f, scr, sizeof scr) != (ssize_t)sizeof scr) LOGW("boot", "%s: short write", raw_path); close(f); }
    }
}

static void draw(int force)
{
    uint64_t now = host_now_ns();
    if (!force && (!dirty_screen || now - t_draw < 300 * MS)) return;
    if (fb.fd < 0 && !raw_path) { dirty_screen = 0; return; }
    t_draw = now;
    dirty_screen = 0;
    char b[96];
    uint16_t txt = RGB(220, 220, 220), dim = RGB(150, 150, 150);
    fill(0, 0, W, H, RGB(0, 0, 0));
    fill(0, 0, W, 44, RGB(0xE8, 0x70, 0x1E));
    draw_text(8, 6, "Режим прошивки", RGB(255, 255, 255), 2);
    int y = 52;
    if (!powered && !boot_auto) {                          /* the big hint: what to do now */
        fill(0, y - 4, W, 42, RGB(0, 70, 0));
        snprintf(b, sizeof b, "Нажмите %s", boot_key_acc);
        draw_text(4, y, b, YELLOW, 1); y += 18;
        draw_text(4, y, "для подключения V_Klay", YELLOW, 1); y += 26;
    } else {
        draw_text(4, y, powered ? "EL71 включён (режим загрузки)" : "EL71 ждёт программу прошивки", GREEN, 1); y += 18;
        draw_text(4, y, "siepatcher или V_Klay (COM)", txt, 1); y += 26;
    }
    snprintf(b, sizeof b, "Порт 127.0.0.1:%u (adb)", port);
    draw_text(4, y, b, dim, 1); y += 18;
    draw_text(4, y, "ПК: tools/el71-flash.sh", dim, 1); y += 24;
    fill(0, y - 4, W, 2, RGB(80, 80, 80));
    draw_text(4, y, cfd >= 0 ? "Состояние (ПК подключён):" : "Состояние (ПК не подключён):", dim, 1); y += 18;
    draw_text(4, y, st_state, st_color, 1); y += 18;
    draw_text(4, y, st_detail, txt, 1); y += 22;
    snprintf(b, sizeof b, "Прочитано: %llu КБ", (unsigned long long)(rd_bytes >> 10));
    draw_text(4, y, b, txt, 1); y += 18;
    snprintf(b, sizeof b, "Записано: %llu КБ (%llu бл.)", (unsigned long long)(wr_bytes >> 10), (unsigned long long)wr_blocks);
    draw_text(4, y, b, txt, 1); y += 18;
    snprintf(b, sizeof b, "Включений: %d, подключений: %d", sessions, conns);
    draw_text(4, y, b, dim, 1);
    fill(0, H - 58, W, 58, RGB(40, 40, 40));
    if (boot_auto) draw_text(4, H - 54, "Подключение без кнопки (auto)", RGB(255, 255, 255), 1);
    else {
        snprintf(b, sizeof b, "%s: включить/перезапуск", boot_key_nom);
        draw_text(4, H - 54, b, RGB(255, 255, 255), 1);
    }
    draw_text(4, H - 36, "Выход в KaiOS: \"Назад\" или", RGB(255, 255, 255), 1);
    draw_text(4, H - 18, "красная (держать 1 с)", RGB(255, 255, 255), 1);
    present();
}

/* quiet: no log line (per-block read states) */
static void set_state_q(const char *s, uint16_t col, const char *detail, int quiet)
{
    if (!quiet && (strcmp(st_state, s) || st_color != col)) LOGI("boot", "state: %s %s", s, detail ? detail : "");
    snprintf(st_state, sizeof st_state, "%s", s);
    st_color = col;
    snprintf(st_detail, sizeof st_detail, "%s", detail ? detail : "");
    dirty_screen = 1;
}
static void set_state(const char *s, uint16_t col, const char *detail) { set_state_q(s, col, detail, 0); }

static void fb_open(void)
{
    raw_path = getenv("EL71_BOOT_RAW");
    if (!fb_opt_dev) return;
    fb.fd = open(fb_opt_dev, O_RDWR | O_CLOEXEC);
    if (fb.fd < 0) { LOGW("boot", "fb %s: %s (no status screen)", fb_opt_dev, strerror(errno)); return; }
    struct fb_fix_screeninfo fix;
    if (ioctl(fb.fd, FBIOGET_VSCREENINFO, &fb.var) || ioctl(fb.fd, FBIOGET_FSCREENINFO, &fix) ||
        fb.var.xres != W || fb.var.yres != H || fb.var.bits_per_pixel != 16) {
        LOGW("boot", "fb %s: not 240x320 RGB565 (no status screen)", fb_opt_dev);
        close(fb.fd);
        fb.fd = -1;
        return;
    }
    fb.line = fix.line_length ? fix.line_length : W * 2;
    fb.bgr = fb.var.red.offset == 0 && fb.var.blue.offset == 11;
    fb.len = fix.smem_len ? fix.smem_len : (size_t)fb.line * fb.var.yres_virtual;
    fb.mem = mmap(NULL, fb.len, PROT_READ | PROT_WRITE, MAP_SHARED, fb.fd, 0);
    if (fb.mem == MAP_FAILED) { LOGW("boot", "fb mmap: %s", strerror(errno)); close(fb.fd); fb.fd = -1; return; }
    if (fb_opt_bl && *fb_opt_bl) {
        int b = open(fb_opt_bl, O_WRONLY | O_CLOEXEC);
        if (b >= 0) { if (write(b, "168\n", 4) != 4) LOGW("boot", "backlight: %s", strerror(errno)); close(b); }
    }
    LOGI("boot", "status screen on %s", fb_opt_dev);
}

/* ---------------- wire trace (EL71_BOOT_TRACE, default on) ----------------
 * Every byte exchanged is logged ("wire" lines in the runner log): one line per run of bytes in one direction (a new
 * run after a direction change or a 20 ms pause), with the pause before it, its length and the bytes (runs > 48 bytes:
 * the first 32 and the last 16).  Keep-alive '.' bytes are counted, bytes ignored while EL71 is "off" are summarised.
 * Size cap EL71_BOOT_TRACE_MAX bytes of log text (default 4 MB), then only the command lines remain. */
enum { TX = 0, RX = 1 };
static int tr_on = 1, tr_mute;
static uint64_t tr_cap = 4u << 20, tr_out;
static int tr_dir;
static size_t tr_n;
static uint64_t tr_t0, tr_tl, tr_prev;   /* run start, last byte of the run, end of the previous run */
static uint8_t tr_head[48], tr_tail[16];
static uint64_t tr_dots, tr_drop;
static uint8_t tr_drop_head[16];

static void tr_line(const char *s)
{
    LOGI("wire", "%s", s);
    tr_out += strlen(s) + 24;
    if (tr_on && tr_out > tr_cap) {
        tr_on = 0;
        LOGW("wire", "trace size cap %llu bytes reached: no more byte trace (EL71_BOOT_TRACE_MAX)", (unsigned long long)tr_cap);
    }
}

static size_t hexs(char *o, const uint8_t *p, size_t n)
{
    size_t k = 0;
    for (size_t i = 0; i < n; i++) k += sprintf(o + k, " %02X", p[i]);
    return k;
}

static void tr_dots_flush(void)
{
    if (!tr_dots) return;
    char s[80];
    snprintf(s, sizeof s, "PC->EL71 keep-alive '.' x%llu", (unsigned long long)tr_dots);
    tr_dots = 0;
    tr_line(s);
}

static void tr_flush(void)
{
    if (!tr_n || !tr_on) { tr_n = 0; return; }
    tr_dots_flush();
    char s[400];
    size_t k = snprintf(s, sizeof s, "%s %6zu B  after %7.1f ms, %6.1f ms long:", tr_dir == TX ? "EL71->PC" : "PC->EL71",
                        tr_n, tr_prev ? (double)(tr_t0 - tr_prev) / MS : 0.0, (double)(tr_tl - tr_t0) / MS);
    if (tr_n <= sizeof tr_head) k += hexs(s + k, tr_head, tr_n);
    else {
        k += hexs(s + k, tr_head, 32);
        k += sprintf(s + k, " ..");
        uint8_t t[16];
        for (int i = 0; i < 16; i++) t[i] = tr_tail[(tr_n - 16 + i) % 16];
        k += hexs(s + k, t, 16);
    }
    tr_prev = tr_tl;
    tr_n = 0;
    tr_line(s);
}

static void tr_feed(int dir, const uint8_t *p, size_t n)
{
    if (!tr_on || !n) return;
    if (dir == RX && tr_mute) {                        /* EL71 is off: the bytes go nowhere */
        for (size_t i = 0; i < n; i++, tr_drop++) if (tr_drop < sizeof tr_drop_head) tr_drop_head[tr_drop] = p[i];
        return;
    }
    uint64_t now = host_now_ns();
    if (dir == RX) {                                   /* a chunk of keep-alives only: count them */
        size_t i = 0;
        while (i < n && p[i] == '.') i++;
        if (i == n && !(tr_n && tr_dir == RX && now - tr_tl < 20 * MS)) { tr_dots += n; return; }
    }
    if (tr_n && (dir != tr_dir || now - tr_tl > 20 * MS)) tr_flush();
    if (!tr_n) { tr_dir = dir; tr_t0 = now; }
    for (size_t i = 0; i < n; i++, tr_n++) {
        if (tr_n < sizeof tr_head) tr_head[tr_n] = p[i];
        tr_tail[tr_n % 16] = p[i];
    }
    tr_tl = now;
}

static void tr_mute_set(int on)
{
    if (on == tr_mute) return;
    tr_flush();
    if (!on && tr_drop) {
        char s[200];
        size_t k = snprintf(s, sizeof s, "PC->EL71 %llu B ignored while EL71 was off, first:", (unsigned long long)tr_drop);
        hexs(s + k, tr_drop_head, tr_drop < 16 ? tr_drop : 16);
        tr_line(s);
        tr_drop = 0;
    }
    tr_mute = on;
}

/* ---------------- keys / signals ---------------- */
static void keys_open(void)
{
    if (!evdev_opt) return;
    const char *dir = evdev_opt_dir ? evdev_opt_dir : "/dev/input";
    DIR *d = opendir(dir);
    if (!d) { LOGW("boot", "%s: %s (no keys)", dir, strerror(errno)); return; }
    struct dirent *e;
    while ((e = readdir(d)) && nk < (int)(sizeof kfd / sizeof kfd[0])) {
        if (strncmp(e->d_name, "event", 5)) continue;
        char p[300], name[128] = "";
        snprintf(p, sizeof p, "%s/%s", dir, e->d_name);
        int fd = open(p, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        if (ioctl(fd, EVIOCGNAME(sizeof name - 1), name) < 0 ||
            (strcmp(name, "qpnp_pon") && strcmp(name, "matrix_keypad") && strcmp(name, "soc:gpio_keys") &&
             strcmp(name, "el71n-inject"))) { close(fd); continue; }
        if (!evdev_opt_nograb && strcmp(name, "el71n-inject") && ioctl(fd, EVIOCGRAB, (void *)1))
            LOGW("boot", "%s: EVIOCGRAB: %s", p, strerror(errno));
        kfd[nk++] = fd;
        LOGI("boot", "keys: %s \"%s\"", p, name);
    }
    closedir(d);
}

static void keys_read(int fd)
{
    struct input_event ev[16];
    ssize_t n = read(fd, ev, sizeof ev);
    uint64_t now = host_now_ns();
    for (ssize_t i = 0; n > 0 && i < n / (ssize_t)sizeof ev[0]; i++) {
        if (ev[i].type != EV_KEY || ev[i].value == 2) continue;
        unsigned c = ev[i].code;
        int down = ev[i].value == 1;
        if (is_red(c)) {
            if (down) { if (!red_down) red_down = now ? now : 1; continue; }
            if (!red_down) continue;
            uint64_t held = now - red_down;
            red_down = 0;
            if (held >= RED_HOLD_NS) { LOGI("boot", "red key held %.1f s: exit", (double)held / 1e9); exit_req = 1; }
            else if (!boot_auto && is_red(boot_key)) { LOGI("boot", "power key (red, short)"); power_req = 1; }
            else LOGI("boot", "red key short press: nothing (hold 1 s = exit)");
        } else if (down && (c == KEY_BACK || c == KEY_BACKSPACE)) {
            LOGI("boot", "exit key %u", c);
            exit_req = 1;
        } else if (down && !boot_auto && (int)c == boot_key) {
            LOGI("boot", "power key %u (%s)", c, boot_key_nom);
            power_req = 1;
        }
    }
}

static void on_sig(int s)
{
    if (s == SIGUSR2) sig_power = 1;
    else sig_off = 1;
}

/* ---------------- I/O ---------------- */
static uint8_t ibuf[65536], obuf[65536];
static size_t ihead, itail, olen;

static void finish(int code)
{
    tr_mute_set(0);
    tr_flush();
    tr_dots_flush();
    LOGI("boot", "flash mode end: %d power-ons, %d connections, read %llu KB, written %llu KB in %llu blocks", sessions,
         conns, (unsigned long long)(rd_bytes >> 10), (unsigned long long)(wr_bytes >> 10), (unsigned long long)wr_blocks);
    set_state("Выход в KaiOS…", RGB(255, 255, 255), "");
    draw(1);
    if (wfd >= 0) fdatasync(wfd);
    runner_exit(code);
}

/* housekeeping between polls: signals, long red press, exit, screen, log */
static void tick(void)
{
    if (sig_power) { sig_power = 0; LOGI("boot", "power key (SIGUSR2)"); power_req = 1; }
    if (sig_off) { sig_off = 0; LOGI("boot", "power off (SIGUSR1)"); off_req = 1; power_req = 0; }
    if (red_down && host_now_ns() - red_down >= RED_HOLD_NS && !exit_req) {
        LOGI("boot", "red key held 1 s: exit");
        exit_req = 1;
    }
    if (exit_req) finish(0);
    draw(0);
    if (tr_n && host_now_ns() - tr_tl > 20 * MS) tr_flush();
    log_flush();
}

static int event(void)
{
    if (off_req) { off_req = 0; return EV_OFF; }
    if (power_req) { power_req = 0; return EV_POWER; }
    return 0;
}

static int flush_out(void)
{
    size_t o = 0;
    tr_feed(TX, obuf, olen);                        /* one line per send, logged when it goes out */
    tr_flush();
    while (o < olen && cfd >= 0) {
        ssize_t n = send(cfd, obuf + o, olen - o, MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd p = { cfd, POLLOUT, 0 };
            poll(&p, 1, 1000);
            continue;
        }
        if (n <= 0) { olen = 0; return -1; }
        o += n;
    }
    olen = 0;
    return cfd >= 0 ? 0 : -1;
}

static void put(uint8_t b) { if (olen == sizeof obuf) flush_out(); obuf[olen++] = b; }

static int send_out(void) { return flush_out() ? EV_DISC : 0; }

/* next byte from the host, or an event (< 0: EV_DISC disconnected, EV_POWER power key, EV_OFF power off).
 * Waits forever (keys, signals, screen refresh in between). */
static int get(void)
{
    int e = event();
    if (e) return e;
    if (ihead < itail) return ibuf[ihead++];
    if (olen && flush_out()) return EV_DISC;
    for (;;) {
        tick();
        if ((e = event())) return e;
        struct pollfd p[10];
        int n = 0;
        p[n++] = (struct pollfd){ cfd, POLLIN, 0 };
        for (int i = 0; i < nk; i++) p[n++] = (struct pollfd){ kfd[i], POLLIN, 0 };
        int r = poll(p, n, red_down ? 50 : 200);
        if (r < 0 && errno != EINTR) die("boot: poll: %s", strerror(errno));
        if (r <= 0) continue;
        for (int i = 1; i < n; i++) if (p[i].revents & POLLIN) keys_read(p[i].fd);
        if (p[0].revents & (POLLIN | POLLHUP | POLLERR)) {
            ssize_t k = recv(cfd, ibuf, sizeof ibuf, 0);
            if (k < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            if (k <= 0) return EV_DISC;
            tr_feed(RX, ibuf, k);
            ihead = 0;
            itail = k;
            if ((e = event())) return e;
            return ibuf[ihead++];
        }
    }
}

static int get32(uint32_t *v)
{
    uint32_t x = 0;
    for (int i = 0; i < 4; i++) { int b = get(); if (b < 0) return b; x = x << 8 | b; }
    *v = x;
    return 0;
}

/* loader address -> flash offset (-1 = not flash).  rx_r6_r7: >= 0x10000000 -> +R9 (0x10000000): A0.. -> B0.. */
static int64_t flash_off(uint32_t a, uint32_t len)
{
    if (a >= 0x10000000u) a += 0x10000000u;
    if (a >= FLASH_ALIAS && (uint64_t)a + len <= (uint64_t)FLASH_ALIAS + FLASH_SIZE) return a - FLASH_ALIAS;
    return -1;
}

static void view(uint32_t a, uint8_t *buf, uint32_t len)   /* loader-visible bytes at a (flash = original view) */
{
    int64_t off = flash_off(a, len);
    if (off >= 0) fv_read(wfd, (uint32_t)off, buf, len);
    else memset(buf, 0, len);                       /* RAM / TCM / other: not modelled */
}

/* ---------------- Chaos ---------------- */
static uint8_t info[128];

static void build_info(void)
{
    uint8_t h[0x40];
    uint16_t sig, r8 = 0;
    uint32_t pinfo = 0, imei = 0, hash = 0;
    memset(info, 0, sizeof info);
    fv_read(wfd, 0x200, h, 4);
    memcpy(&sig, h + 2, 2);
    if (sig == 0x534C) {
        memcpy(&r8, h, 2);
        pinfo = 0x210; imei = 0x65C; hash = 0x238;
        if (r8 & 2) { imei += 4; hash += 4; }
    } else {
        fv_read(wfd, 0x1200, h, 4);
        memcpy(&sig, h + 2, 2);
        if (sig == 0x534C) { memcpy(&r8, h, 2); pinfo = 0x3E000; imei = 0x3E410; hash = 0x3E400; }
    }
    if (pinfo) {
        fv_read(wfd, pinfo, info, 0x20);
        fv_read(wfd, imei, info + 0x20, 0x10);
        fv_read(wfd, hash, info + 0x30, 0x10);
    } else LOGW("boot", "no phone info signature 'LS' at A0000202/A0001202: info block without model/IMEI");
    uint32_t base = FLASH_BASE;
    memcpy(info + 0x40, &base, 4);
    memcpy(info + 0x48, &r8, 2);
    info[0x50] = 0x20; info[0x51] = 0x00; info[0x52] = 0x19; info[0x53] = 0x88;   /* ST 0020:8819 */
    info[0x54] = 1;            /* chips */
    info[0x55] = 0x0A;         /* CFI 2Ah: write buffer 2^10 */
    info[0x56] = 2;            /* CFI 13h: command set 0002 (ST/Intel ext.) -> buffer program E9 */
    info[0x57] = 1;            /* CFI 2Ch: 1 erase region */
    static const uint8_t reg[16] = { 0xFF, 0x00, 0x00, 0x04, 0xFF, 0xFF, 0xFF, 0xFF,   /* CFI 2Dh..: 256 x 0x400*256 */
                                     0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memcpy(info + 0x58, reg, sizeof reg);
    uint16_t otp[9];
    flash_host_otp0(otp, 9);                        /* [0] = index 0x80 (lock), [1..8] = 0x81..0x88 */
    uint32_t x = 0x3F7E532;
    for (int i = 0; i < 4; i++) {
        uint32_t wv = otp[1 + 2 * i] | (uint32_t)otp[2 + 2 * i] << 16;
        if (wv == 0xFFFFFFFFu) break;
        x ^= wv;
    }
    memcpy(info + 0x44, &x, 4);
}

static uint32_t crc_tab[256];
static void crc_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_tab[i] = c;
    }
}

static bool is_chaos(const uint8_t *l, size_t n)
{
    static const uint32_t sig[] = { 0xE3A000A5u /* mov r0,#0xA5 */, 0xE3500041u /* cmp r0,#'A' */,
                                    0xE3500046u /* cmp r0,#'F' */, 0xE3500052u /* cmp r0,#'R' */ };
    int have = 0;
    for (unsigned k = 0; k < 4; k++)
        for (size_t i = 0; i + 4 <= n; i += 4) { uint32_t w; memcpy(&w, l + i, 4); if (w == sig[k]) { have++; break; } }
    return have == 4;
}

static uint8_t fdata[BLK];

static int cmd_read(void)
{
    uint32_t a, n;
    int e;
    if ((e = get32(&a)) || (e = get32(&n))) return e;
    char d[64];
    snprintf(d, sizeof d, "%08X +%X", a, n);
    set_state_q("Чтение флеша", RGB(120, 200, 255), d, 1);
    LOGD("boot", "R %s", d);
    uint8_t x = 0;
    static uint8_t buf[0x10000];
    for (uint32_t done = 0; done < n;) {
        uint32_t k = n - done < sizeof buf ? n - done : sizeof buf;
        view(a + done, buf, k);
        for (uint32_t i = 0; i < k; i++) { x ^= buf[i]; put(buf[i]); }
        done += k;
        rd_bytes += k;
    }
    put('O'); put('K'); put(x); put(0);
    e = send_out();
    set_state_q("Загрузчик Chaos: готов", GREEN, d, 1);
    return e;
}

static int cmd_flash(void)
{
    uint32_t a, n;
    int e;
    if ((e = get32(&a)) || (e = get32(&n))) return e;
    char d[64];
    snprintf(d, sizeof d, "%08X +%X", a, n);
    LOGI("boot", "F %s: receiving", d);
    uint8_t x = 0;
    for (uint32_t i = 0; i < n; i++) {
        int b = get();
        if (b < 0) { LOGW("boot", "F %s: interrupted after %u bytes (nothing written)", d, i); return b; }
        if (i < BLK) fdata[i] = b;
        x ^= b;
    }
    int c = get();
    if (c < 0) return c;
    if (c != x) { LOGW("boot", "F %s: checksum error -> BB BB", d); put(0xBB); put(0xBB); return send_out(); }
    uint32_t aa = a >= 0x10000000u ? a + 0x10000000u : a;
    if (!n || (aa & ~(BLK - 1)) != ((aa + n - 1) & ~(BLK - 1))) { LOGW("boot", "F %s: crosses a 256 KB block -> FF FF", d); put(0xFF); put(0xFF); return send_out(); }
    int64_t off = flash_off(a, n);
    if (off < 0) { LOGW("boot", "F %s: not flash -> FF FF", d); put(0xFF); put(0xFF); return send_out(); }
    set_state("Запись флеша", RGB(255, 120, 120), d);
    draw(1);
    put(1); put(1);
    if ((e = send_out())) return e;
    if (fv_program(wfd, (uint32_t)off, fdata, n)) { put(0xFF); put(0xFF); return send_out(); }
    put(2); put(2);
    put(3); put(3);
    static uint8_t chk[BLK];
    fv_read(wfd, (uint32_t)off, chk, n);
    uint32_t sum = 0;
    for (uint32_t i = 0; i + 1 < n; i += 2) sum += chk[i] | chk[i + 1] << 8;
    if (memcmp(chk, fdata, n)) LOGE("boot", "F %s: read-back of the original view differs from the data!", d);
    put(sum & 0xFF); put(sum >> 8 & 0xFF);
    put('O'); put('K');
    wr_bytes += n;
    wr_blocks++;
    LOGI("boot", "F %s: written", d);
    e = send_out();
    set_state("Загрузчик Chaos: готов", GREEN, d);
    return e;
}

/* EL71 switched on: the boot ROM's serial boot ("AT" -> C0, loader -> C1).  0 = the loader runs, < 0 = event. */
static int brom(void)
{
    set_state("BROM: ждёт AT от ПК", YELLOW, "");
    int prev = 0, b;
    uint64_t t0 = host_now_ns();
    for (;;) {
        if ((b = get()) < 0) return b;
        if ((prev == 'A' || prev == 'a') && (b == 'T' || b == 't')) break;
        prev = b;
    }
    put(0xC0);
    if (send_out()) return EV_DISC;
    LOGI("boot", "BROM: AT -> C0 (NewSGOLD) %.2f s after power-on", (double)(host_now_ns() - t0) / 1e9);
    set_state("BROM: приём загрузчика", YELLOW, "");
    static uint8_t ldr[65536];
    unsigned len;
    for (;;) {
        unsigned skipped = 0;
        while ((b = get()) != 0x30) { if (b < 0) return b; skipped++; }   /* more "AT" after C0: ignored */
        int lo = get(), hi = get();
        if (lo < 0) return lo;
        if (hi < 0) return hi;
        len = lo | hi << 8;
        LOGI("boot", "BROM: 30 (%u bytes skipped before it), loader length %u", skipped, len);
        uint8_t x = 0;
        for (unsigned i = 0; i < len; i++) { if ((b = get()) < 0) return b; ldr[i] = b; x ^= b; }
        if ((b = get()) < 0) return b;
        if (b == x) break;
        LOGW("boot", "BROM: loader checksum error (%u bytes, got %02X, want %02X) -> 1C", len, b, x);
        put(0x1C);
        if (send_out()) return EV_DISC;
    }
    put(0xC1);
    uint32_t crc = 0xFFFFFFFFu;
    for (unsigned i = 0; i < len; i++) crc = crc_tab[(crc ^ ldr[i]) & 0xFF] ^ (crc >> 8);
    bool chaos = is_chaos(ldr, len);
    LOGI("boot", "BROM: loader %u bytes, crc32 %08x, %s -> C1, loader: A5", len, ~crc,
         chaos ? "Chaos loader" : "NOT a Chaos loader (answering with the Chaos protocol anyway)");
    build_info();
    put(0xA5);                                      /* the loader starts and says hello */
    if (send_out()) return EV_DISC;
    set_state(chaos ? "Загрузчик Chaos запущен" : "Загрузчик (не Chaos?) запущен", GREEN, "ждёт \"A\" от ПК");
    return 0;
}

/* the Chaos loader (chaos_x85 / the NewSGOLD loader of V_Klay's driver): returns an event (EV_QUIT = 'Q') */
static int chaos(void)
{
    int b;
    unsigned skipped = 0;
    while ((b = get()) != 'A') { if (b < 0) return b; skipped++; }   /* '.' and the rest: ignored */
    put('R');
    if (send_out()) return EV_DISC;
    LOGI("boot", "loader: A -> R (%u bytes before it ignored)", skipped);
    set_state("Загрузчик Chaos: готов", GREEN, "");
    for (;;) {
        if ((b = get()) < 0) return b;
        int r = 0;
        switch (b) {
        case 'A': put('R'); r = send_out(); LOGD("boot", "A -> R"); break;
        case '.': break;
        case 'I':
            for (int i = 0; i < 128; i++) put(info[i]);
            r = send_out();
            LOGI("boot", "I: 128-byte info block (model \"%.16s\", base %08X, 256 x 256 KB)", (const char *)info, FLASH_BASE);
            break;
        case 'H': {
            int s = get();
            if (s < 0) return s;
            put('h');
            if ((r = send_out())) break;
            LOGI("boot", "H %02X -> h; waiting for A at the new speed", s);
            unsigned sk = 0;
            while ((b = get()) != 'A') { if (b < 0) return b; sk++; }
            put('H');
            r = send_out();
            LOGI("boot", "H: A -> H (speed index %d; TCP: no baud rate; %u bytes skipped)", s, sk);
            break;
        }
        case 'R': r = cmd_read(); break;
        case 'F': r = cmd_flash(); break;
        case 'T': {
            uint32_t a, n;
            if ((r = get32(&a)) || (r = get32(&n))) break;
            uint8_t res = 0xFF;
            static uint8_t buf[0x10000];
            for (uint32_t done = 0; done < n && res;) {
                uint32_t k = n - done < sizeof buf ? n - done : sizeof buf;
                view(a + done, buf, k);
                for (uint32_t i = 0; i < k; i++) if (buf[i] != 0xFF) { res = 0; break; }
                done += k;
            }
            put(res);
            r = send_out();
            LOGI("boot", "T %08X +%X -> %02X", a, n, res);
            break;
        }
        case 'C': {                                 /* siepatcher: CRC32 of a range */
            uint32_t a, n;
            if ((r = get32(&a)) || (r = get32(&n))) break;
            uint32_t c = 0xFFFFFFFFu;
            static uint8_t buf[0x10000];
            for (uint32_t done = 0; done < n;) {
                uint32_t k = n - done < sizeof buf ? n - done : sizeof buf;
                view(a + done, buf, k);
                for (uint32_t i = 0; i < k; i++) c = crc_tab[(c ^ buf[i]) & 0xFF] ^ (c >> 8);
                done += k;
            }
            put(c); put(c >> 8); put(c >> 16); put(c >> 24);
            r = send_out();
            LOGI("boot", "C %08X +%X -> %08X", a, n, c);
            break;
        }
        case 'U': {                                 /* V_Klay optAuthorization=1 (x65 drivers): 'U' + 4 bytes, no answer */
            uint32_t k;
            if ((r = get32(&k))) break;
            LOGI("boot", "U %08X: authorization accepted (no answer; V_Klay checks with A -> R)", k);
            break;
        }
        case 0xF1: LOGI("boot", "F1 (V_Klay 'command with no answer'): ignored"); break;
        case 'Z': LOGI("boot", "Z (unisiemens quit): ignored"); break;
        case 'Q':
            LOGI("boot", "Q: loader quit -> EL71 off (watchdog reset)");
            return EV_QUIT;
        default:
            LOGW("boot", "unknown command byte %02X ignored", b);
        }
        if (r) return r;
    }
}

static void disconnect(void)
{
    tr_mute_set(0);
    tr_flush();
    tr_dots_flush();
    if (cfd >= 0) close(cfd);
    cfd = -1;
    ihead = itail = olen = 0;
    LOGI("boot", "host disconnected; read %llu KB, written %llu KB so far", (unsigned long long)(rd_bytes >> 10),
         (unsigned long long)(wr_bytes >> 10));
}

static void boot_key_config(void)
{
    const char *k = getenv("EL71_BOOT_KEY");
    if (!k || !*k || !strcmp(k, "green") || !strcmp(k, "send") || !strcmp(k, "call")) return;
    if (!strcmp(k, "auto") || !strcmp(k, "none")) { boot_auto = 1; boot_key_nom = "auto"; return; }
    if (!strcmp(k, "red") || !strcmp(k, "end") || !strcmp(k, "power")) {
        boot_key = KEY_POWER; boot_key_acc = "красную кнопку (коротко)"; boot_key_nom = "Красная (коротко)"; return;
    }
    if (!strcmp(k, "ok")) { boot_key = KEY_OK; boot_key_acc = "кнопку OK"; boot_key_nom = "OK"; return; }
    if (atoi(k) > 0) { boot_key = atoi(k); boot_key_acc = "кнопку питания"; boot_key_nom = "Кнопка"; return; }
    LOGW("boot", "EL71_BOOT_KEY=%s: unknown (green|red|ok|auto|CODE), using green", k);
}

void bootmode_run(const char *work, const char *patches_bin)
{
    signal(SIGPIPE, SIG_IGN);
    struct sigaction sa = { .sa_handler = on_sig };   /* no SA_RESTART: poll() returns at once */
    sigaction(SIGUSR1, &sa, NULL);
    sigaction(SIGUSR2, &sa, NULL);
    const char *p = bootmode_opt && *bootmode_opt ? bootmode_opt : getenv("EL71_CABLE");
    port = p && atoi(p) > 0 ? (unsigned)atoi(p) : 2771;
    const char *t = getenv("EL71_BOOT_TRACE");
    if (t && !strcmp(t, "0")) tr_on = 0;
    if ((t = getenv("EL71_BOOT_TRACE_MAX")) && strtoull(t, NULL, 0)) tr_cap = strtoull(t, NULL, 0);
    boot_key_config();
    if (!work) die("boot: no working copy");
    wfd = open(work, O_RDWR | O_CLOEXEC);
    if (wfd < 0) die("boot: %s: %s", work, strerror(errno));
    if (fv_load(patches_bin, work)) die("boot: cannot read %s", patches_bin ? patches_bin : "(no patches.bin)");
    crc_init();
    fb_open();
    keys_open();
    lfd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    int one = 1;
    setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in sa_in = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
    if (bind(lfd, (struct sockaddr *)&sa_in, sizeof sa_in) || listen(lfd, 1)) die("boot: tcp 127.0.0.1:%u: %s", port, strerror(errno));
    LOGI("boot", "FLASH MODE: BROM serial boot on tcp 127.0.0.1:%u, working copy %s (%u runner edits hidden, %u user sites)",
         port, work, fv_nedits(), fv_nusersites());
    LOGI("boot", "power key: %s (EL71_BOOT_KEY); exit: back or red held 1 s; SIGUSR2 = power key, SIGUSR1 = power off; "
         "byte trace %s (cap %llu B)", boot_auto ? "none (auto)" : boot_key_nom, tr_on ? "on" : "off",
         (unsigned long long)tr_cap);
    int armed = boot_auto;                          /* EL71 switched on before / without a PC connection */
    for (;;) {
        if (cfd < 0) {                              /* wait for the PC (VirtualBox COM port / siepatcher) */
            powered = armed;
            if (armed) set_state("Включён: ждёт подключения ПК", YELLOW, "");
            else set_state("Выключен", YELLOW, "");
            draw(1);
            for (;;) {
                tick();
                int e = event();
                if (e == EV_POWER && !armed) { armed = 1; powered = 1; LOGI("boot", "power on without a PC: BROM will answer the next connection"); set_state("Включён: ждёт подключения ПК", YELLOW, ""); }
                else if (e == EV_POWER) LOGI("boot", "power key: already on");
                else if (e == EV_OFF) { armed = boot_auto; powered = armed; set_state("Выключен", YELLOW, ""); }
                struct pollfd pf[9];
                int n = 0;
                pf[n++] = (struct pollfd){ lfd, POLLIN, 0 };
                for (int i = 0; i < nk; i++) pf[n++] = (struct pollfd){ kfd[i], POLLIN, 0 };
                int r = poll(pf, n, red_down ? 50 : 200);
                if (r < 0 && errno != EINTR) die("boot: poll: %s", strerror(errno));
                if (r <= 0) continue;
                for (int i = 1; i < n; i++) if (pf[i].revents & POLLIN) keys_read(pf[i].fd);
                if (!(pf[0].revents & POLLIN)) continue;
                cfd = accept4(lfd, NULL, NULL, SOCK_CLOEXEC);
                if (cfd >= 0) break;
            }
            setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
            conns++;
            ihead = itail = olen = 0;
            tr_prev = 0;
            LOGI("boot", "host connected (connection %d), EL71 %s", conns, armed ? "on: BROM answers" : "off: waiting for the power key");
        }
        int r;
        if (!armed) {                               /* EL71 off: whatever the PC sends goes nowhere */
            powered = 0;
            set_state("Выключен", YELLOW, "ПК подключён, ждём кнопку");
            draw(1);
            tr_mute_set(1);
            do r = get(); while (r >= 0 || r == EV_OFF);
            tr_mute_set(0);
            if (r == EV_DISC) { disconnect(); continue; }
            LOGI("boot", "power on: EL71 boot ROM starts (serial boot)");
        }
        ihead = itail;                              /* what came before the power-on is lost */
        armed = boot_auto;
        powered = 1;
        sessions++;
        r = brom();
        if (!r) r = chaos();
        switch (r) {
        case EV_DISC:
            disconnect();
            armed = boot_auto;
            break;
        case EV_POWER:
            LOGI("boot", "power key during the session: EL71 restarts into the boot ROM");
            armed = 1;
            break;
        case EV_OFF:
            LOGI("boot", "power off (on demand)");
            armed = boot_auto;
            break;
        case EV_QUIT:
            armed = boot_auto;
            break;
        }
        if (cfd >= 0 && !armed) set_state("Выключен", YELLOW, r == EV_QUIT ? "загрузчик завершён (Q)" : "");
        draw(1);
    }
}
