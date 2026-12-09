/* dev/flashled.c — EL71 camera flash / torch LED -> Nokia 2780 flashlight (see include/flashled.h).
 * Firmware side (sw45, found 2026-12-09 by tracing the GPIO PIN registers under qemu-arm):
 *   - board siemens-el71: LED_FL_EN = DSPIN1 = pin 63, LED_FL_TRIG = I2S1_CLK1 = pin 112, LED_FL_OFF = T_OUT0 = pin 43;
 *   - only LED_FL_EN is ever toggled: the light driver writes PIN63 = 0x700 (manual, out, high) / 0x500 (low) at
 *     A0521658; A0521CD8 (Flashlight_Timer expiry) parks pins 63 and 112 with 0xD00 (low).  Pins 43/112 stay
 *     ALT outputs set at boot (0x10 / 0x50) and never change for the torch or the camera flash;
 *   - users: SetIllumination(ILLUMINATION_DEV_LIGHTER = 3, ...) (swi 0x008, A04BD61C; state table A8D8726C,
 *     RamLighterPower A8D87350), torch = camera key held in idle (toggle), camera flash = pre-flash 13 ms +
 *     flash 500 ms per photo when Options -> Flash is On (or Automatic in the dark).
 * Host side: GPIO output hook (thread F, chained) -> wanted state -> thread "flash" writes the brightness file
 * (a CCI/I2C LED driver write can take milliseconds: never on thread F).  Off at exit (dev fini = exit hook, runs
 * on quit, signals, guest crash and die()) and on a guest reset. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <pthread.h>
#include <time.h>
#include "dev.h"
#include "log.h"
#include "ipc.h"
#include "timers.h"
#include "sysregs.h"
#include "hwlink.h"
#include "flashled.h"

#define NO_FLASH_FLAG   "/data/local/el71n/NO_FLASHLIGHT"     /* user switch: never touch the Nokia flashlight */
#define NO_FLASH_FLAG2  "/data/local/tmp/el71n/NO_FLASHLIGHT"

static struct {
    void (*prev_hook)(unsigned, int);
    volatile int want;                /* guest LED state, written on thread F */
    volatile unsigned gen, done_gen;  /* change counter / last one the writer handled */
    char *path;                       /* NULL = model only */
    char on_val[16];
    int wakefd[2];
    int started;
    volatile int host;                /* value written last: -1 none, 0 off, else on */
    volatile int lit;                 /* a non-zero write was attempted and not yet undone */
    volatile int stopping;
    volatile uint64_t hold_until;     /* camera still in progress: keep the Nokia LED on until then (host ns) */
    pthread_mutex_t mu;
    uint64_t n_on, on_since_ns, on_total_ns;
} fl = { .wakefd = { -1, -1 }, .host = -1, .mu = PTHREAD_MUTEX_INITIALIZER };

static int no_flash(void)
{
    return access(NO_FLASH_FLAG, F_OK) == 0 || access(NO_FLASH_FLAG2, F_OK) == 0;
}

static int write_val(const char *s)
{
    int fd = open(fl.path, O_WRONLY | O_TRUNC | O_CLOEXEC);   /* O_TRUNC: plain files in tests; sysfs ignores it */
    if (fd < 0) return -1;
    ssize_t n = write(fd, s, strlen(s));
    int e = errno;
    close(fd);
    errno = e;
    return n == (ssize_t)strlen(s) ? 0 : -1;
}

/* thread "flash" (or the exit path with stopping set): bring the file to the wanted state */
static void apply(void)
{
    pthread_mutex_lock(&fl.mu);
    unsigned g = fl.gen;
    int on = (fl.want || host_now_ns() < fl.hold_until) && !fl.stopping;
    int v = on ? 1 : 0;
    if (fl.path && fl.host != v && !(fl.stopping && !fl.lit)) {
        if (no_flash()) {
            static int said;
            if (on && !said++) LOGI("led", "flash LED on ignored (NO_FLASHLIGHT flag)");
        } else {
            if (on) fl.lit = 1;
            if (write_val(on ? fl.on_val : "0") == 0) {
                fl.host = v;
                if (!on) fl.lit = 0;
            } else {
                static int warned;
                if (warned++ < 3) LOGW("led", "%s <- %s: %s", fl.path, on ? fl.on_val : "0", strerror(errno));
            }
        }
    }
    fl.done_gen = g;
    pthread_mutex_unlock(&fl.mu);
}

static void *flash_thread(void *arg)
{
    for (;;) {
        struct pollfd p = { fl.wakefd[0], POLLIN, 0 };
        uint64_t now = host_now_ns(), hu = fl.hold_until;
        int to = hu > now ? (int)((hu - now) / 1000000u) + 1 : -1;     /* re-check when a still hold ends */
        if (poll(&p, 1, to) > 0) { char b[32]; ssize_t r = read(fl.wakefd[0], b, sizeof b); (void)r; }
        if (fl.stopping) break;
        apply();
    }
    return NULL;
}

static void wake(void)
{
    __atomic_add_fetch(&fl.gen, 1, __ATOMIC_RELEASE);
    if (fl.wakefd[1] >= 0) { char c = 1; ssize_t r = write(fl.wakefd[1], &c, 1); (void)r; }
}

static void set_guest(int on, const char *why)
{
    if (on == fl.want) return;
    uint64_t now = host_now_ns();
    if (on) { fl.n_on++; fl.on_since_ns = now; }
    else if (fl.on_since_ns) { fl.on_total_ns += now - fl.on_since_ns; fl.on_since_ns = 0; }
    fl.want = on;
    LOGI("led", "EL71 flash LED %s (%s)%s", on ? "on" : "off", why, fl.path ? "" : " [model only]");
    wake();
}

/* GPIO output changes (thread F) */
static void gpio_hook(unsigned pin, int level)
{
    if (fl.prev_hook) fl.prev_hook(pin, level);
    if (pin == GPIO_PIN_LED_FL_EN) set_guest(level > 0, "LED_FL_EN");
}

int flashled_enable(const char *path)
{
    if (!path || !*path) return -1;
    pthread_mutex_lock(&fl.mu);
    free(fl.path);
    fl.path = strdup(path);
    fl.host = -1;
    /* on value = the LED's max_brightness (sysfs), else 255 */
    int maxb = 255;
    char mp[512];
    const char *sl = strrchr(path, '/');
    snprintf(mp, sizeof mp, "%.*smax_brightness", sl ? (int)(sl - path + 1) : 0, path);
    FILE *f = fopen(mp, "r");
    if (f) { int v; if (fscanf(f, "%d", &v) == 1 && v > 0) maxb = v; fclose(f); }
    snprintf(fl.on_val, sizeof fl.on_val, "%d", maxb);
    pthread_mutex_unlock(&fl.mu);
    if (!fl.started) {
        if (pipe2(fl.wakefd, O_CLOEXEC | O_NONBLOCK)) { LOGW("led", "pipe: %s", strerror(errno)); return -1; }
        if (ipc_spawn("flash", flash_thread, NULL)) { LOGW("led", "cannot start thread"); return -1; }
        fl.started = 1;
    }
    LOGI("led", "EL71 flash/torch LED -> %s (on = %s)%s", fl.path, fl.on_val,
         no_flash() ? "; NO_FLASHLIGHT flag present: not written" : "");
    wake();
    return 0;
}

int flashled_guest_on(void) { return fl.want; }

void flashled_hold_for_still(int on)
{
    if (on) {
        if (!fl.want) return;                 /* a still without the flash */
        fl.hold_until = host_now_ns() + FLASHLED_STILL_HOLD_NS;
        LOGI("led", "flash still requested: Nokia LED kept on until the still arrives (<= %.1f s)",
             FLASHLED_STILL_HOLD_NS / 1e9);
    } else {
        if (!fl.hold_until) return;
        fl.hold_until = 0;
    }
    wake();
}
int flashled_host_value(void) { return fl.host; }
uint64_t flashled_count_on(void) { return fl.n_on; }

void flashled_sync(void)
{
    for (int i = 0; i < 2000 && __atomic_load_n(&fl.done_gen, __ATOMIC_ACQUIRE) != fl.gen; i++) {
        struct timespec ts = { 0, 1000000 };
        nanosleep(&ts, NULL);
    }
}

void flashled_off_now(void)
{
    fl.stopping = 1;
    if (!fl.path) return;
    apply();                              /* takes the mutex: waits for a write in progress, then "0" if lit */
    if (fl.wakefd[1] >= 0) { char c = 1; ssize_t r = write(fl.wakefd[1], &c, 1); (void)r; }
}

/* --hw items for this device (hwlink.c accepts and ignores them): sys -> Nokia sysfs LED if present,
 * flash=PATH -> PATH, noflash -> model only */
static void parse_hw(void)
{
    if (!hwlink_opt) return;
    char *dup = strdup(hwlink_opt), *save = NULL;
    const char *path = NULL;
    int sys = 0, off = 0;
    for (char *t = strtok_r(dup, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
        if (!strcmp(t, "sys")) sys = 1;
        else if (!strcmp(t, "noflash")) off = 1;
        else if (!strncmp(t, "flash=", 6)) path = t + 6;
    }
    if (!off) {
        if (path) flashled_enable(path);
        else if (sys) {
            if (access(FLASHLED_SYSFS, W_OK) == 0) flashled_enable(FLASHLED_SYSFS);
            else LOGI("led", "no %s: EL71 flash LED is model only", FLASHLED_SYSFS);
        }
    }
    free(dup);
}

static void flashled_reset(void)
{
    if (fl.want) set_guest(0, "reset");
}

static void flashled_fini(void)
{
    if (fl.on_since_ns) fl.on_total_ns += host_now_ns() - fl.on_since_ns, fl.on_since_ns = 0;
    int was_lit = fl.lit;
    flashled_off_now();
    if (fl.n_on || was_lit)
        LOGI("led", "%llu flash LED switch-ons, lit %.1f s in all; at exit: %s", (unsigned long long)fl.n_on,
             fl.on_total_ns / 1e9, !fl.path ? "model only" : was_lit ? (fl.lit ? "switch-off FAILED" : "switched off")
             : "was off");
}

static int flashled_init(void)
{
    fl.prev_hook = gpio_output_hook;
    gpio_output_hook = gpio_hook;
    parse_hw();
    return 0;
}

EL71_DEVICE(flashled, .init = flashled_init, .reset = flashled_reset, .fini = flashled_fini, .prio = 25);
