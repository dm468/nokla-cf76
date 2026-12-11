/* evdev.c — M2-T5 evdev keyboard backend (evdev.h): Nokia 2780 Flip input devices -> EL71 keypad + slider,
 * emergency exit combo.  Device facts: research/F-phone-platform.md §5 (EVIOCGNAME, key lists, hall = key 249). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <poll.h>
#include <sys/epoll.h>
#include <time.h>
#include <sys/ioctl.h>
#include <linux/input.h>
#include "evdev.h"
#include "input.h"
#include "ipc.h"
#include "sysregs.h"
#include "timers.h"
#include "log.h"
#include "sublcd.h"

_Static_assert(sizeof(struct input_event) == 16, "32-bit struct input_event expected (kernel 4.9 ABI)");

int evdev_opt;
int evdev_opt_nograb;
int evdev_opt_emergency;        /* --evdev-emergency: END 3 s / '*'+'#' 1 s exit (off by default, M2-L) */
const char *evdev_opt_dir = "/dev/input";
void (*evdev_exit_fn)(int code) = ipc_request_exit;

#define KEY_FLIP  249           /* hall_sensor: down = flip closed */
#ifndef KEY_NUMERIC_STAR
#define KEY_NUMERIC_STAR  0x20a
#define KEY_NUMERIC_POUND 0x20b
#endif

/* Nokia 2780 Flip key (Linux code, /system/usr/keylayout) -> EL71 key.  Keep README-phone.md / STATUS in sync. */
static const struct { uint16_t lin; int el71; const char *what; } map[] = {
    { KEY_1, EKEY_1, "1" }, { KEY_2, EKEY_2, "2" }, { KEY_3, EKEY_3, "3" }, { KEY_4, EKEY_4, "4" },
    { KEY_5, EKEY_5, "5" }, { KEY_6, EKEY_6, "6" }, { KEY_7, EKEY_7, "7" }, { KEY_8, EKEY_8, "8" },
    { KEY_9, EKEY_9, "9" }, { KEY_0, EKEY_0, "0" },
    { KEY_NUMERIC_STAR, EKEY_STAR, "*" }, { KEY_NUMERIC_POUND, EKEY_HASH, "#" },
    { KEY_UP, EKEY_NAV_UP, "d-pad up" }, { KEY_DOWN, EKEY_NAV_DOWN, "d-pad down" },
    { KEY_LEFT, EKEY_NAV_LEFT, "d-pad left" }, { KEY_RIGHT, EKEY_NAV_RIGHT, "d-pad right" },
    { KEY_OK, EKEY_NAV_CENTER, "OK (d-pad centre)" },
    { KEY_OPTION, EKEY_SOFT_LEFT, "left soft key" }, { KEY_INFO, EKEY_SOFT_RIGHT, "right soft key" },
    { KEY_SEND, EKEY_SEND, "green call" }, { KEY_POWER, EKEY_END_CALL, "red END/POWER" },
    { KEY_BACK, EKEY_PLAY_PAUSE, "back (C)" }, { KEY_MENU, EKEY_MENU_OVL, "menu (overlay trigger; left soft key without a daemon; EL71_MENU_KEY=music: MUSIC)" },
    { KEY_VOLUMEUP, EKEY_VOL_UP, "volume +" }, { KEY_VOLUMEDOWN, EKEY_VOL_DOWN, "volume -" },
    { KEY_PROG1, EKEY_CAMERA, "side key (PROG1)" },
    { KEY_HOMEPAGE, EKEY_XBOX, "Xbox button (test hook: evinj xbox; the Nokia has no such key)" },
};

/* the Nokia Menu key: EL71_MENU_KEY = overlay (default: input.h EKEY_MENU_OVL = the game overlay, or the left
 * soft key while no overlay daemon polls), music (EKEY_MUSIC: the firmware's media app opens over anything; the
 * old mapping), lsoft (always the left soft key).  Read at the first Menu press; tests: evdev_set_menu_key(). */
static int menu_key = -1;

int evdev_set_menu_key(const char *mode)
{
    if (!mode || !*mode || !strcasecmp(mode, "overlay") || !strcasecmp(mode, "ovl")) menu_key = EKEY_MENU_OVL;
    else if (!strcasecmp(mode, "music") || !strcasecmp(mode, "media")) menu_key = EKEY_MUSIC;
    else if (!strcasecmp(mode, "lsoft") || !strcasecmp(mode, "soft")) menu_key = EKEY_SOFT_LEFT;
    else {
        LOGW("evdev", "EL71_MENU_KEY=%s: unknown (overlay, music, lsoft); overlay", mode);
        menu_key = EKEY_MENU_OVL;
        return -1;
    }
    return 0;
}

int evdev_map_key(unsigned code)
{
    if (code == KEY_MENU) {
        if (menu_key < 0) {
            evdev_set_menu_key(getenv("EL71_MENU_KEY"));
            LOGI("evdev", "Menu key -> %s", menu_key == EKEY_MUSIC ? "EL71 MUSIC (EL71_MENU_KEY=music)" :
                 menu_key == EKEY_SOFT_LEFT ? "EL71 left soft key" : "game overlay (left soft key without a daemon)");
        }
        return menu_key;
    }
    for (size_t i = 0; i < ARRAY_SIZE(map); i++)
        if (map[i].lin == code) return map[i].el71;
    return -1;
}

int evdev_role_for_name(const char *name, int *grab)
{
    static const struct { const char *name; int role, grab; } devs[] = {
        { "matrix_keypad", EVR_KEYS, 1 }, { "qpnp_pon", EVR_KEYS, 1 }, { "soc:gpio_keys", EVR_KEYS, 1 },
        { "hall_sensor", EVR_FLIP, 0 }, { "el71n-inject", EVR_KEYS | EVR_FLIP, 0 },
    };
    for (size_t i = 0; i < ARRAY_SIZE(devs); i++)
        if (!strcmp(devs[i].name, name)) { if (grab) *grab = devs[i].grab; return devs[i].role; }
    return 0;
}

/* ---------------- key state, emergency combo (thread evdev; tests call directly) ---------------- */
static uint8_t held[KEY_CNT];         /* Linux codes currently down (as delivered) */
static uint64_t t_end, t_sh;          /* hold start of END / of "* and # together"; 0 = not held */
static int fired;
static uint64_t n_keys, n_unmapped, n_flip;

void evdev_reset_state(void)
{
    memset(held, 0, sizeof held);
    t_end = t_sh = 0;
    fired = 0;
}

static int fire(const char *why)
{
    if (fired) return 0;
    fired = 1;
    LOGW("evdev", "EMERGENCY EXIT: %s -> runner exit %d", why, EVDEV_EXIT_CODE);
    log_flush();
    evdev_exit_fn(EVDEV_EXIT_CODE);
    return 1;
}

int evdev_tick(uint64_t now, int *next_ms)
{
    int64_t next = -1;
    if (t_end) {
        uint64_t due = t_end + EVDEV_END_HOLD_MS * 1000000ull;
        if (now >= due) return fire("END/POWER held 3 s");
        next = (int64_t)((due - now) / 1000000u) + 1;
    }
    if (t_sh) {
        uint64_t due = t_sh + EVDEV_SH_HOLD_MS * 1000000ull;
        if (now >= due) return fire("'*' + '#' held 1 s");
        int64_t ms = (int64_t)((due - now) / 1000000u) + 1;
        if (next < 0 || ms < next) next = ms;
    }
    if (next_ms) *next_ms = (int)next;
    return 0;
}

int evdev_feed(int role, unsigned code, int value, uint64_t now)
{
    if (code >= KEY_CNT || value == 2) return 0;          /* autorepeat: the firmware repeats by itself */
    int down = value != 0;
    if (code == KEY_FLIP && (role & EVR_FLIP)) {
        n_flip++;
        LOGI("evdev", "flip %s -> slider %s", down ? "closed" : "open", down ? "closed" : "open");
        switch_event(SW_SLIDER, !down);
        sublcd_flip(down);                                /* outer screen: on for a while when closed */
        return 0;
    }
    if (!(role & EVR_KEYS)) return 0;
    if (held[code] == down) return 0;                     /* duplicate (resync) */
    held[code] = (uint8_t)down;
    if (down) sublcd_key();                               /* wakes the outer screen while the flip is closed */
    int k = evdev_map_key(code);
    if (k < 0) { n_unmapped++; LOGD("evdev", "key %u %s: not mapped", code, down ? "down" : "up"); }
    else {
        n_keys += down;
        LOGD("evdev", "key %u %s -> EL71 %03x", code, down ? "down" : "up", k);
        key_event(k, down);
    }
    if (!evdev_opt_emergency) return 0;                  /* exit = EL71 power-off (PMIC) -> runner exit 0 */
    if (code == KEY_POWER) t_end = down ? (now ? now : 1) : 0;
    if (code == KEY_NUMERIC_STAR || code == KEY_NUMERIC_POUND)
        t_sh = held[KEY_NUMERIC_STAR] && held[KEY_NUMERIC_POUND] ? (now ? now : 1) : 0;
    return evdev_tick(now, NULL);
}

/* ---------------- devices ---------------- */
#define MAXDEV 8
static struct evdev_dev { int fd, role, grabbed, ep; char path[64], name[64]; } devs[MAXDEV];
static int ndev;

static int bit_set(const uint8_t *bits, unsigned n) { return (bits[n / 8] >> (n % 8)) & 1; }

/* after SYN_DROPPED / at start: bring held[] (and the slider) in line with the kernel key state */
static void resync(struct evdev_dev *d, int initial)
{
    uint8_t bits[KEY_CNT / 8 + 1];
    memset(bits, 0, sizeof bits);
    if (ioctl(d->fd, EVIOCGKEY(sizeof bits), bits) < 0) { LOGW("evdev", "%s: EVIOCGKEY: %s", d->path, strerror(errno)); return; }
    if (d->role & EVR_FLIP) {
        int closed = bit_set(bits, KEY_FLIP);
        if (initial) {               /* before the guest runs: set the pin level directly, no edge */
            gpio_slider_set(!closed);
            LOGI("evdev", "%s: flip %s at start", d->path, closed ? "CLOSED" : "open");
        } else switch_event(SW_SLIDER, !closed);
    }
    if (d->role & EVR_KEYS) {
        uint64_t now = host_now_ns();
        for (size_t i = 0; i < ARRAY_SIZE(map); i++) {
            unsigned c = map[i].lin;
            if (bit_set(bits, c) != held[c]) {
                if (initial) { held[c] = 0; continue; }   /* keys held while starting: ignore until released */
                evdev_feed(EVR_KEYS, c, bit_set(bits, c), now);
            }
        }
    }
}

static void add_dev(const char *path)
{
    if (ndev >= MAXDEV) return;
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) { LOGW("evdev", "%s: %s", path, strerror(errno)); return; }
    char name[64] = "";
    if (ioctl(fd, EVIOCGNAME(sizeof name - 1), name) < 0) { close(fd); return; }
    int grab = 0, role = evdev_role_for_name(name, &grab);
    if (!role) { LOGD("evdev", "%s \"%s\": not used", path, name); close(fd); return; }
    struct evdev_dev *d = &devs[ndev++];
    d->fd = fd;
    d->role = role;
    snprintf(d->path, sizeof d->path, "%.63s", path);
    snprintf(d->name, sizeof d->name, "%s", name);
    if (grab && !evdev_opt_nograb) {
        if (ioctl(fd, EVIOCGRAB, (void *)1) == 0) d->grabbed = 1;
        else LOGW("evdev", "%s: EVIOCGRAB: %s (KaiOS will see these keys too)", path, strerror(errno));
    }
    LOGI("evdev", "%s \"%s\": %s%s", path, name, role == EVR_FLIP ? "flip -> slider" :
         role == EVR_KEYS ? "keys" : "keys + flip", d->grabbed ? ", grabbed" : ", not grabbed");
    resync(d, 1);
}

static void drop_dev(int i, const char *why)
{
    LOGW("evdev", "%s \"%s\": %s, closed", devs[i].path, devs[i].name, why);
    close(devs[i].fd);           /* also leaves the epoll set */
    devs[i].fd = -1;
    devs[i].ep = 0;
}

void pm_activity(const char *why);

/* epoll with EPOLLWAKEUP (power, dev/pm.c): while a key / flip event that woke the suspended system waits to be
 * read, the kernel keeps a wakeup source for this reader, so the system cannot suspend again before the key reaches
 * EL71 (needs CAP_BLOCK_SUSPEND: root; ignored otherwise) */
static void *evdev_thread(void *arg)
{
    (void)arg;
    uint64_t fired_at = 0;
    int ep = epoll_create1(EPOLL_CLOEXEC);
    if (ep < 0) { LOGE("evdev", "epoll_create1: %s", strerror(errno)); return NULL; }
    for (;;) {
        int n = 0;
        for (int i = 0; i < ndev; i++)
            if (devs[i].fd >= 0) {
                n++;
                if (!devs[i].ep) {
                    struct epoll_event ev = { .events = EPOLLIN | EPOLLWAKEUP, .data.u32 = (uint32_t)i };
                    if (epoll_ctl(ep, EPOLL_CTL_ADD, devs[i].fd, &ev) == 0) devs[i].ep = 1;
                    else LOGW("evdev", "%s: epoll_ctl: %s", devs[i].path, strerror(errno));
                }
            }
        int to = -1;
        uint64_t now = host_now_ns();
        if (!fired && evdev_tick(now, &to)) fired_at = now;
        if (fired) {                                  /* thread F should exit now; make sure it does */
            if (!fired_at) fired_at = now;
            if (now - fired_at > 4000000000ull) {
                LOGE("evdev", "runner did not exit 4 s after the emergency request: _exit(%d)", EVDEV_EXIT_CODE);
                log_flush();
                _exit(EVDEV_EXIT_CODE);
            }
            to = 200;
        }
        if (n == 0 && to < 0) to = 1000;
        struct epoll_event evs[MAXDEV];
        int r = epoll_wait(ep, evs, MAXDEV, to);
        if (r < 0 && errno != EINTR) { LOGE("evdev", "epoll_wait: %s", strerror(errno)); return NULL; }
        if (r <= 0) continue;
        pm_activity("key");                           /* before the read: the kernel's wakeup source still holds */
        for (int j = 0; j < r; j++) {
            int i = (int)evs[j].data.u32;
            if (i < 0 || i >= ndev) continue;
            struct evdev_dev *d = &devs[i];
            if (d->fd < 0) continue;
            if (evs[j].events & (EPOLLERR | EPOLLHUP)) { drop_dev(i, "hangup"); continue; }
            if (!(evs[j].events & EPOLLIN)) continue;
            struct input_event ev[32];
            ssize_t k = read(d->fd, ev, sizeof ev);
            if (k < 0) {
                if (errno == EAGAIN || errno == EINTR) continue;
                drop_dev(i, strerror(errno));
                continue;
            }
            now = host_now_ns();
            for (int e = 0; e < (int)(k / (ssize_t)sizeof ev[0]); e++) {
                if (ev[e].type == EV_SYN && ev[e].code == SYN_DROPPED) { LOGW("evdev", "%s: SYN_DROPPED, resync", d->path); resync(d, 0); }
                else if (ev[e].type == EV_KEY && evdev_feed(d->role, ev[e].code, ev[e].value, now) && !fired_at) fired_at = now;
            }
        }
    }
    return NULL;
}

static void evdev_fini(void)
{
    LOGI("evdev", "%llu key presses delivered, %llu unmapped events, %llu flip changes",
         (unsigned long long)n_keys, (unsigned long long)n_unmapped, (unsigned long long)n_flip);
    /* fds (and grabs) are released by the kernel at _exit */
}

void evdev_init(void)
{
    if (!evdev_opt) return;
    DIR *dir = opendir(evdev_opt_dir);
    if (!dir) { LOGW("evdev", "%s: %s: no evdev input", evdev_opt_dir, strerror(errno)); return; }
    char paths[32][64];
    int np = 0;
    struct dirent *de;
    while ((de = readdir(dir)) && np < 32)
        if (!strncmp(de->d_name, "event", 5)) snprintf(paths[np++], sizeof paths[0], "%.40s/%.20s", evdev_opt_dir, de->d_name);
    closedir(dir);
    qsort(paths, np, sizeof paths[0], (int (*)(const void *, const void *))strcmp);
    for (int i = 0; i < np; i++) add_dev(paths[i]);
    if (!ndev) { LOGW("evdev", "no known input device in %s", evdev_opt_dir); return; }
    keypad_poll_start();
    at_exit_hook(evdev_fini);
    if (ipc_spawn("evdev", evdev_thread, NULL)) die("evdev: cannot start thread");
    if (evdev_opt_emergency)
        LOGI("evdev", "%d devices; emergency exit: END held %d s or '*'+'#' held %d s", ndev,
             EVDEV_END_HOLD_MS / 1000, EVDEV_SH_HOLD_MS / 1000);
    else LOGI("evdev", "%d devices; no emergency key combo (exit = EL71 switch-off: hold red END)", ndev);
}
