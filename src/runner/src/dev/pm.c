/* dev/pm.c — power manager for phone sessions: the Linux system may suspend while EL71 idles.
 *
 * Off unless EL71_SUSPEND=1 (el71.sh: file $P/SUSPEND).  Then the runner owns the session wakelock (EL71_PM_WL, default
 * "el71n", the one el71.sh takes at the start) and holds it only while EL71 is busy:
 *   - the display is lit (PMIC light registers, as fb.c), sound plays (snd.c), a call is up (gsm/gsmnet.c),
 *     a data-cable client is connected, Bluetooth has an ACL link;
 *   - the first EL71_PM_BOOT_S (180) seconds of the session;
 *   - EL71_PM_EVENT_S (10) seconds after any wake event: a key (input.c), a modem message (gsm/modem.c), the RTC
 *     wake alarm.  pm_activity() takes a timed wakelock "<WL>_evt" at once from the calling thread, so the system
 *     cannot go back to sleep before thread F has seen the event;
 *   and EL71_PM_GRACE_S (15) seconds after the last busy condition.  The system then suspends when nothing else
 *   holds a wakelock (android.system.suspend; USB connected = never).
 * While the system is suspended the process is frozen and CLOCK_MONOTONIC (host_now_ns) stops: the emulated
 * machine pauses as a whole, every device timer and the TPU frame sequence keep their order (nothing to catch up);
 * the RTC jumps by the suspended time on resume (dev/rtc.c), so the clock shows the wall time.
 * Wake sources: keypad / flip / power key (gpio_keys, hall: kernel wakeup sources; the runner's evdev reader takes
 * pm_activity), QMI indications of the modem (the IPC router keeps a wakeup source per port while a message is
 * unread: incoming call, SMS, USSD), and the EL71 RTC alarm (alarm clock, organizer if it uses the RTC alarm):
 * a CLOCK_BOOTTIME_ALARM timerfd in thread "pm" (epoll EPOLLWAKEUP) armed EL71_PM_ALARM_EARLY_S (3) s before
 * the RTC ALARM compare.  Nucleus timers of the firmware pause during the suspend (they are not wake sources).
 * Stats line every 60 s and at exit: holds, releases, held time, wake alarms. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/epoll.h>
#include <sys/timerfd.h>
#include "dev.h"
#include "log.h"
#include "timers.h"
#include "fb.h"
#include "sysregs.h"
#include "ipc.h"

#ifndef CLOCK_BOOTTIME_ALARM
#define CLOCK_BOOTTIME_ALARM 9
#endif

/* other models (weak: not every build / test links them) */
int snd_busy(void);
bool gsmnet_in_call(void);
int bt_links(void);
int cable_connected(void);
int64_t rtc_alarm_in_s(void);
extern uint64_t rtc_suspend_secs;

#define PM_LIGHT_CONTROL_REG 0x14   /* as fb.c (PM_LIGHT_CONTROL / PWM1) */
#define PM_LIGHT_PWM1_REG    0x12

static struct {
    bool on;
    char wl[32], evt[40], dir[128];
    int boot_s, event_s, grace_s, early_s;
    htimer_t *tick;
    uint64_t start, last_busy, held_since, held_ns;
    volatile uint64_t event_until;          /* host_now_ns(); any thread */
    int held;                               /* -1 unknown */
    unsigned busy_bits;
    uint64_t holds, releases, events, alarms, evt_locks;
    int tfd, ep;
    int64_t alarm_armed_s;                  /* rtc_alarm_in_s() target the timerfd was armed for (-1 none) */
    uint64_t alarm_armed_at;
} pm = { .held = -1, .tfd = -1, .ep = -1, .alarm_armed_s = -1 };

bool pm_enabled(void) { return pm.on; }

/* Lean host ticks (power): the cable / Bluetooth drains and the key queue run on events with a slow safety tick
 * instead of 1 ms / 10 ms polling.  (With the old virtual cell the GSM frame timing needed the old polling; the GSM
 * of today has no frame timing, docs/GSM-HLE.md.)  EL71_PWR_LEAN=0 forces the old polling.  Evaluated at each use. */
bool pm_lean_ticks(void)
{
    static int env = -2;
    if (env == -2) { const char *e = getenv("EL71_PWR_LEAN"); env = e && *e ? atoi(e) != 0 : -1; }
    return env >= 0 ? env : 1;
}

static int sysfs_write(const char *file, const char *val)
{
    char p[192];
    snprintf(p, sizeof p, "%s/%s", pm.dir, file);
    int fd = open(p, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = write(fd, val, strlen(val));
    close(fd);
    return n == (ssize_t)strlen(val) ? 0 : -1;
}

/* any thread: a wake event (key, modem message, alarm): stay awake EL71_PM_EVENT_S, starting now */
void pm_activity(const char *why)
{
    if (!pm.on) return;
    uint64_t until = host_now_ns() + (uint64_t)pm.event_s * 1000000000ull, cur = pm.event_until;
    while (cur < until && !__atomic_compare_exchange_n(&pm.event_until, &cur, until, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {}
    __atomic_add_fetch(&pm.events, 1, __ATOMIC_RELAXED);
    if (__atomic_load_n(&pm.held, __ATOMIC_SEQ_CST) == 1) return;     /* the session lock is held anyway */
    char v[64];
    snprintf(v, sizeof v, "%s %llu", pm.evt, (unsigned long long)pm.event_s * 1000000000ull);
    if (sysfs_write("wake_lock", v) == 0) __atomic_add_fetch(&pm.evt_locks, 1, __ATOMIC_RELAXED);
    LOGD("pm", "wake event (%s): timed wakelock %s", why ? why : "?", v);
    if (pm.tick) htimer_post(pm.tick);
}

static bool screen_lit(void)
{
    return fb_bl_from_pmic(pmic_reg(PM_LIGHT_CONTROL_REG), pmic_reg(PM_LIGHT_PWM1_REG), 255) > 0;
}

static void set_held(int h, unsigned why)
{
    if (h == pm.held) return;
    uint64_t now = host_now_ns();
    if (h) {
        if (sysfs_write("wake_lock", pm.wl)) LOGW("pm", "%s/wake_lock: %s", pm.dir, strerror(errno));
        pm.holds++;
        pm.held_since = now;
        LOGI("pm", "wakelock %s held (busy %s%s%s%s%s%s%s)", pm.wl, why & 1 ? "screen " : "", why & 2 ? "sound " : "",
             why & 4 ? "call " : "", why & 8 ? "bt " : "", why & 16 ? "cable " : "", why & 32 ? "boot " : "",
             why & 64 ? "event" : "");
    } else {
        if (sysfs_write("wake_unlock", pm.wl)) LOGW("pm", "%s/wake_unlock: %s", pm.dir, strerror(errno));
        pm.releases++;
        if (pm.held == 1) pm.held_ns += now - pm.held_since;
        LOGI("pm", "wakelock %s released: EL71 idle %d s (system may suspend)", pm.wl, pm.grace_s);
    }
    __atomic_store_n(&pm.held, h, __ATOMIC_SEQ_CST);
}

/* RTC alarm -> wake alarm (thread F; the timerfd is armed relative, in CLOCK_BOOTTIME_ALARM) */
static void arm_alarm(void)
{
    if (pm.tfd < 0) return;
    int64_t s = rtc_alarm_in_s();
    uint64_t now = host_now_ns();
    /* re-arm when the target moved (compare against the target as predicted from the last arming) */
    int64_t pred = pm.alarm_armed_s < 0 ? -1 : pm.alarm_armed_s - (int64_t)((now - pm.alarm_armed_at) / 1000000000ull);
    if (s == pred || (s >= 0 && pred >= 0 && llabs(s - pred) <= 1)) return;
    struct itimerspec its;
    memset(&its, 0, sizeof its);
    if (s >= 0) {
        int64_t w = s - pm.early_s;
        if (w < 1) w = 1;
        its.it_value.tv_sec = (time_t)w;
    }
    if (timerfd_settime(pm.tfd, 0, &its, NULL)) LOGW("pm", "wake alarm: %s", strerror(errno));
    pm.alarm_armed_s = s;
    pm.alarm_armed_at = now;
    if (s >= 0) LOGI("pm", "wake alarm armed: EL71 RTC alarm in %lld s", (long long)s);
    else LOGD("pm", "wake alarm cleared");
}

static void tick(void *o)
{
    (void)o;
    uint64_t now = host_now_ns();
    unsigned b = 0;
    if (screen_lit()) b |= 1;
    if (snd_busy()) b |= 2;
    if (gsmnet_in_call()) b |= 4;                         /* a call is up (gsm/gsmnet.c) */
    if (bt_links()) b |= 8;
    if (cable_connected()) b |= 16;
    if (now - pm.start < (uint64_t)pm.boot_s * 1000000000ull) b |= 32;
    if (now < pm.event_until) b |= 64;
    if (b) pm.last_busy = now;
    pm.busy_bits = b;
    set_held(b || now - pm.last_busy < (uint64_t)pm.grace_s * 1000000000ull, b);
    arm_alarm();
}

static void *pm_thread(void *arg)
{
    (void)arg;
    for (;;) {
        struct epoll_event ev;
        int n = epoll_wait(pm.ep, &ev, 1, -1);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0) { LOGW("pm", "epoll_wait: %s", strerror(errno)); return NULL; }
        uint64_t v;
        if (read(pm.tfd, &v, sizeof v) == (ssize_t)sizeof v) {
            __atomic_add_fetch(&pm.alarms, 1, __ATOMIC_RELAXED);
            LOGI("pm", "wake alarm fired (EL71 RTC alarm due)");
            pm_activity("rtc alarm");
        }
    }
    return NULL;
}

static void stats(int lvl)
{
    uint64_t held = pm.held_ns + (pm.held == 1 ? host_now_ns() - pm.held_since : 0);
    log_msg(lvl, "pm", "held %.0f s of %.0f s (%llu holds, %llu releases), wake events %llu (timed locks %llu), wake alarms %llu, "
            "RTC +%llu s after suspends, busy now %02x", held / 1e9, (host_now_ns() - pm.start) / 1e9,
            (unsigned long long)pm.holds, (unsigned long long)pm.releases, (unsigned long long)pm.events,
            (unsigned long long)pm.evt_locks, (unsigned long long)pm.alarms, (unsigned long long)rtc_suspend_secs,
            pm.busy_bits);
}

static void stats_cb(void *o) { (void)o; stats(LOG_INFO); }
static void pm_fini(void) { if (pm.on) stats(LOG_INFO); }

static int env_int(const char *n, int d) { const char *e = getenv(n); return e && *e ? atoi(e) : d; }

static int pm_init(void)
{
    const char *e = getenv("EL71_SUSPEND");
    if (!e || strcmp(e, "1")) return 0;
    snprintf(pm.wl, sizeof pm.wl, "%s", getenv("EL71_PM_WL") ? getenv("EL71_PM_WL") : "el71n");
    snprintf(pm.evt, sizeof pm.evt, "%s_evt", pm.wl);
    snprintf(pm.dir, sizeof pm.dir, "%s", getenv("EL71_PM_SYSFS") ? getenv("EL71_PM_SYSFS") : "/sys/power");
    pm.boot_s = env_int("EL71_PM_BOOT_S", 180);
    pm.event_s = env_int("EL71_PM_EVENT_S", 10);
    pm.grace_s = env_int("EL71_PM_GRACE_S", 15);
    pm.early_s = env_int("EL71_PM_ALARM_EARLY_S", 3);
    pm.start = pm.last_busy = host_now_ns();
    pm.on = true;
    pm.tfd = timerfd_create(CLOCK_BOOTTIME_ALARM, TFD_CLOEXEC | TFD_NONBLOCK);
    if (pm.tfd < 0) {
        LOGW("pm", "timerfd CLOCK_BOOTTIME_ALARM: %s: no wake alarm (EL71 alarms only fire while awake)", strerror(errno));
    } else {
        pm.ep = epoll_create1(EPOLL_CLOEXEC);
        struct epoll_event ev = { .events = EPOLLIN | EPOLLWAKEUP };
        if (pm.ep < 0 || epoll_ctl(pm.ep, EPOLL_CTL_ADD, pm.tfd, &ev) ||
            ipc_spawn("pm", pm_thread, NULL)) {
            LOGW("pm", "wake alarm thread: %s", strerror(errno));
            close(pm.tfd);
            pm.tfd = -1;
        }
    }
    pm.tick = htimer_new("pm", tick, NULL);
    htimer_periodic(pm.tick, 1000000000ull);
    htimer_periodic(htimer_new("pm-stats", stats_cb, NULL), 60000000000ull);
    at_exit_hook(pm_fini);
    LOGI("pm", "suspend allowed while EL71 idles: wakelock %s/%s only while busy (boot %d s, event %d s, grace %d s), "
         "wake alarm %s", pm.dir, pm.wl, pm.boot_s, pm.event_s, pm.grace_s, pm.tfd >= 0 ? "on" : "off");
    tick(NULL);
    return 0;
}

EL71_DEVICE(pm, .init = pm_init, .fini = NULL, .prio = 90);
