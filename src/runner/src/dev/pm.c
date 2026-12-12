/* dev/pm.c — power manager for phone sessions: the Linux system suspends while EL71 idles.
 *
 * On by default when /sys/power/wake_lock is writable (the phone, as root); EL71_SUSPEND=0 (el71.conf) = off, =1 =
 * on.  The runner owns the session wakelock (EL71_PM_WL, default "el71n", the one el71.sh takes at the start) and
 * holds it only while EL71 is busy:
 *   - the display is lit (PMIC light registers, as fb.c), sound plays (snd.c), a call is up (gsm/gsmnet.c),
 *     a data-cable client is connected, Bluetooth has an ACL link (e.g. the Xbox pad);
 *   - the first EL71_PM_BOOT_S (180) seconds of the session;
 *   - EL71_PM_EVENT_S (15) seconds after any wake event: a key / the flip (evdev.c), a modem indication
 *     (gsm/modem.c: incoming call, SMS, USSD), the RTC wake alarm, a power-supply uevent (charger plug / unplug).
 *     pm_activity() takes a timed wakelock "<WL>_evt" at once from the calling thread, so the system cannot go back
 *     to sleep before thread F has seen the event, and EL71 has lit its screen (ring, SMS) by the end of it;
 *   and EL71_PM_GRACE_S (15) seconds after the last busy condition.  The system then suspends when nothing else
 *   holds a wakelock (android.system.suspend autosuspend; USB connected = never: the gadget holds its own).
 *   At exit the lock is taken again (runh.sh / el71.sh release it after KaiOS is back).
 * Time while the system is suspended ("pause" semantics): the process is frozen and CLOCK_MONOTONIC (host_now_ns)
 * stops, so the emulated machine pauses as a whole: the OS tick (TPU), STM, GPTU/CAPCOM and every Nucleus/GBS timer
 * keep their order and resume where they were (nothing to catch up, no tick storm).  Only the RTC shows the wall
 * clock: it jumps by the suspended time on resume (dev/rtc.c), and an ALARM compare inside the gap still fires.
 * Why not wake at the next firmware timer deadline: idle EL71 always has one within 1..2 ticks (task "Task Fm" polls
 * with NU_Sleep(1) at A04F5520, a 1..2-tick GBS timer, 8+ periodic 1-s GBS timers; EL71_PM_DIAG below), so real-time
 * firmware timers would mean a wake-up per second; the firmware's own deep sleep (idle A04D7DF4 -> ITCM 0x1530) is
 * blocked by the same timers and by peripheral mask bit 0x04000000 (A8D956FC).  What must run on wall time uses the
 * RTC: the EL71 alarm clock / organizer = RTC ALARM -> a CLOCK_BOOTTIME_ALARM timerfd in thread "pm" (epoll
 * EPOLLWAKEUP) armed EL71_PM_ALARM_EARLY_S (3) s before the compare; network state comes as modem indications.
 * Wake sources: keypad / flip / power key (gpio_keys, hall: kernel wakeup sources; evdev reader EPOLLWAKEUP +
 * pm_activity), QMI indications (the IPC router keeps a wakeup source per port while a message is unread), the RTC
 * wake alarm, charger plug / unplug (power_supply uevent on a netlink socket in thread "pm", EPOLLWAKEUP).
 * GPS (dev/gps.c): an open ELF GPS session is NOT a busy condition; set_held() stops the GNSS engine (gps_pm_idle)
 * right before it releases the wakelock and starts it again when EL71 is busy again.
 * Wi-Fi adb (adb_guard below): while EL71 idles and no USB host is connected, TCP to adbd (EL71_PM_ADB_PORT, 5555)
 * is refused, so a PC's "adb connect" session (1-s TCP keepalives = a wake-up a second) cannot keep the phone awake.
 * Stats line every 60 s and at exit: holds, releases, held time, wake events, wake alarms, resumes / suspended time. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <sys/socket.h>
#include <linux/netlink.h>
#include <linux/genetlink.h>
#include <dirent.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <spawn.h>
#include "dev.h"
#include "log.h"
#include "timers.h"
#include "fb.h"
#include "sysregs.h"
#include "ipc.h"
#include "nucleus.h"

#ifndef CLOCK_BOOTTIME_ALARM
#define CLOCK_BOOTTIME_ALARM 9
#endif

/* other models (weak: not every build / test links them) */
int snd_busy(void);
bool gsmnet_in_call(void);
int bt_links(void);
int cable_connected(void);
int64_t rtc_alarm_in_s(void);
void gps_pm_idle(bool idle);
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
    int tfd, ep, uev;
    uint64_t uevents, resumes, susp_ns, susp_seen;   /* power-supply uevents; resumes seen, suspended ns (BOOTTIME-MONO) */
    int64_t alarm_armed_s;                  /* rtc_alarm_in_s() target the timerfd was armed for (-1 none) */
    uint64_t alarm_armed_at;
} pm = { .held = -1, .tfd = -1, .ep = -1, .uev = -1, .alarm_armed_s = -1, .susp_seen = UINT64_MAX };

static int env_int(const char *n, int d);
static void wifi_filters_want(bool on);
static void wifi_filters(bool on);
static void adb_guard_want(bool on);
static void adb_guard(bool on);
static bool usb_host_connected(void);
bool pm_enabled(void) { return pm.on; }
/* any thread: the system may suspend now (EL71 idle, session lock released) — e.g. gsm/modem.c stops its polls */
bool pm_idle(void) { return pm.on && __atomic_load_n(&pm.held, __ATOMIC_SEQ_CST) == 0; }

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
        gps_pm_idle(true);              /* GPS engine off before the system may suspend (dev/gps.c) */
        if (sysfs_write("wake_unlock", pm.wl)) LOGW("pm", "%s/wake_unlock: %s", pm.dir, strerror(errno));
        pm.releases++;
        if (pm.held == 1) pm.held_ns += now - pm.held_since;
        LOGI("pm", "wakelock %s released: EL71 idle %d s (system may suspend)", pm.wl, pm.grace_s);
    }
    __atomic_store_n(&pm.held, h, __ATOMIC_SEQ_CST);
    if (h) gps_pm_idle(false);          /* EL71 busy again: GPS engine back on (if a session is open) */
    wifi_filters_want(!h);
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

static bool pm_test_no_ext;                 /* unit tests: ignore the device models' busy states */

/* BOOTTIME - MONOTONIC grew = the system was suspended (thread F, pm tick) */
static void resume_check(void)
{
    struct timespec b, m;
    if (clock_gettime(CLOCK_BOOTTIME, &b) || clock_gettime(CLOCK_MONOTONIC, &m)) return;
    int64_t d = ((int64_t)b.tv_sec - m.tv_sec) * 1000000000ll + (b.tv_nsec - m.tv_nsec);
    if (d < 0) d = 0;
    if (pm.susp_seen == UINT64_MAX || (uint64_t)d < pm.susp_seen) { pm.susp_seen = (uint64_t)d; return; }
    uint64_t add = (uint64_t)d - pm.susp_seen;
    if (add < 100000000u) return;                   /* clock jitter */
    pm.susp_seen = (uint64_t)d;
    pm.resumes++;
    pm.susp_ns += add;
    LOGI("pm", "resumed after %.1f s suspended (#%llu, %.0f s in all)", add / 1e9, (unsigned long long)pm.resumes,
         pm.susp_ns / 1e9);
}

static void tick(void *o)
{
    (void)o;
    resume_check();
    uint64_t now = host_now_ns();
    unsigned b = 0;
    if (!pm_test_no_ext) {
        if (screen_lit()) b |= 1;
        if (snd_busy()) b |= 2;
        if (gsmnet_in_call()) b |= 4;                     /* a call is up (gsm/gsmnet.c) */
        if (bt_links()) b |= 8;
        if (cable_connected()) b |= 16;
    }
    if (now - pm.start < (uint64_t)pm.boot_s * 1000000000ull) b |= 32;
    if (now < pm.event_until) b |= 64;
    if (b) pm.last_busy = now;
    pm.busy_bits = b;
    set_held(b || now - pm.last_busy < (uint64_t)pm.grace_s * 1000000000ull, b);
    adb_guard_want(pm.held == 0 && !usb_host_connected());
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
        if (n == 0) continue;
        if (ev.data.fd == pm.uev) {                 /* power-supply uevent: charger plugged / unplugged, level */
            char buf[4096];
            ssize_t r;
            bool ps = false;
            while ((r = recv(pm.uev, buf, sizeof buf - 1, MSG_DONTWAIT)) > 0) {
                buf[r] = 0;
                const char *name = NULL, *online = NULL;
                bool psu = false;
                for (char *q = buf; q < buf + r; q += strlen(q) + 1) {
                    if (!strcmp(q, "SUBSYSTEM=power_supply")) psu = true;
                    else if (!strncmp(q, "POWER_SUPPLY_NAME=", 18)) name = q + 18;
                    else if (!strncmp(q, "POWER_SUPPLY_ONLINE=", 20)) online = q + 20;
                }
                /* only a change of a charger input's ONLINE counts (battery / fuel-gauge updates do not) */
                if (!psu || !name || !online) continue;
                static char last[4][24];
                int slot = -1;
                for (int i = 0; i < 4 && slot < 0; i++)
                    if (!last[i][0] || (!strncmp(last[i], name, strlen(name)) && last[i][strlen(name)] == '=')) slot = i;
                char cur[24];
                snprintf(cur, sizeof cur, "%.20s=%c", name, online[0]);
                if (slot >= 0 && strcmp(last[slot], cur)) {
                    if (last[slot][0]) { ps = true; LOGI("pm", "power supply: %s", cur); }
                    snprintf(last[slot], sizeof last[slot], "%s", cur);
                }
            }
            if (ps) {
                __atomic_add_fetch(&pm.uevents, 1, __ATOMIC_RELAXED);
                pm_activity("power supply");
            }
            continue;
        }
        uint64_t v;
        if (read(pm.tfd, &v, sizeof v) == (ssize_t)sizeof v) {
            __atomic_add_fetch(&pm.alarms, 1, __ATOMIC_RELAXED);
            LOGI("pm", "wake alarm fired (EL71 RTC alarm due)");
            pm_activity("rtc alarm");
        }
    }
    return NULL;
}

/* Own autosleep loop (EL71_PM_AUTOSLEEP, default on): KaiOS enables android.system.suspend's autosuspend only
 * from b2g (screen off), and EL71 mode stops b2g — on the test phone the service had no suspend thread at all, so the
 * system never tried to suspend (phone test 2026-12-11: 0 attempts in 34 min unplugged).  The classic sequence:
 * read /sys/power/wakeup_count (the kernel blocks the read while any wakeup source is active: our "el71n", the USB
 * gadget, IPC router messages, keys ...), write it back (fails if an event came in between), write "mem" to
 * /sys/power/state (returns after the resume, or fails: back-off 1 s doubling to 60 s). */
static uint64_t as_ok, as_fail;

/* Wi-Fi RX filters while EL71 idles (Android's screen-off sequence, prima driver commands through wpa_supplicant's
 * control socket): RXFILTER-ADD 0..3 (broadcast, unicast, IPv4/IPv6 multicast rules) + RXFILTER-START +
 * SETSUSPENDMODE 1 drop broadcast / multicast frames in the WLAN firmware; unicast to the phone still wakes it.
 * Phone 2026-12-11: WLAN RX wake source qcom_rx_wakelock 94 -> 6 activations / 30 s.  Undone when EL71 is busy.
 * EL71_PM_WIFI_FILTER=0 = off.  Socket: EL71_PM_WPA_CTRL (default /data/vendor/wifi/wpa/sockets/wlan0). */
static int wpa_cmd(const char *cmd)
{
    const char *path = getenv("EL71_PM_WPA_CTRL") ? getenv("EL71_PM_WPA_CTRL") : "/data/vendor/wifi/wpa/sockets/wlan0";
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    struct sockaddr_un me = { .sun_family = AF_UNIX }, to = { .sun_family = AF_UNIX };
    snprintf(me.sun_path + 1, sizeof me.sun_path - 1, "el71pm-wpa-%d", (int)getpid());   /* abstract name */
    snprintf(to.sun_path, sizeof to.sun_path, "%s", path);
    struct timeval tv = { 2, 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    int rc = -1;
    char r[128];
    if (bind(fd, (struct sockaddr *)&me, (socklen_t)(offsetof(struct sockaddr_un, sun_path) + 1 + strlen(me.sun_path + 1))) == 0 &&
        sendto(fd, cmd, strlen(cmd), 0, (struct sockaddr *)&to, sizeof to) == (ssize_t)strlen(cmd)) {
        ssize_t n = recv(fd, r, sizeof r - 1, 0);
        if (n > 0) { r[n] = 0; rc = strncmp(r, "OK", 2) ? 1 : 0; }
    }
    close(fd);
    return rc;
}

static pthread_mutex_t wf_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t wf_cv = PTHREAD_COND_INITIALIZER;
static int wf_want = -1, ag_want = -1;
static void wifi_filters(bool on);
/* thread "pm-wifi": applies the RX filter state set_held() asks for and the adb guard tick() asks for
 * (wpa_supplicant round trips and iptables runs stay off thread F) */
static void *wifi_thread(void *arg)
{
    (void)arg;
    for (;;) {
        pthread_mutex_lock(&wf_mu);
        while (wf_want < 0 && ag_want < 0) pthread_cond_wait(&wf_cv, &wf_mu);
        int w = wf_want, a = ag_want;
        wf_want = ag_want = -1;
        pthread_mutex_unlock(&wf_mu);
        if (w >= 0) wifi_filters(w);
        if (a >= 0) adb_guard(a);
    }
    return NULL;
}
static void wifi_filters_want(bool on)
{
    if (!env_int("EL71_PM_WIFI_FILTER", 1)) return;
    pthread_mutex_lock(&wf_mu);
    wf_want = on;
    pthread_cond_signal(&wf_cv);
    pthread_mutex_unlock(&wf_mu);
}

/* adb over Wi-Fi while EL71 idles (phone night 2026-12-11/12, logs-user/1212-0931): the PC's adb server kept its
 * "adb connect 192.168.1.100:5555" transport open all night; adb sets TCP keepalive with a 1-s idle/interval on it,
 * every probe is unicast to the phone, and WoWLAN "any" wakes for it -> ~1 wake-up a second, 8.5 h long
 * (dmesg: every resume preceded by "RX Data frame is UC ... src addr 192.168.1.111", the PC; good hour = right after
 * the adb server restart dropped that transport).  So while EL71 idles and no USB host is connected (USB connected =
 * no suspend anyway, and USB adb stays the way in), the runner inserts an iptables rule that answers TCP to the adb
 * port with a reset: the next keepalive kills the PC's connection, adb's few reconnect attempts are refused, and the
 * PC stops sending.  Busy EL71 (key, flip, call...) / USB / exit = rule removed, "adb connect" works again.
 * PC test 2026-12-12: the rule turns the adb transport "offline" at once; adb retries every ~3 s and drops the
 * device after ~63 s (20 refused connects), then the PC sends nothing more.
 * EL71_PM_ADB_PORT=0 = off (Wi-Fi adb keeps working while idle, each keepalive wakes the phone). */
static int adb_port(void) { static int p = -2; if (p == -2) p = env_int("EL71_PM_ADB_PORT", 5555); return p; }
static bool usb_host_connected(void)
{
    if (adb_port() <= 0 || pm_test_no_ext) return true;          /* (guard off: never asked for) */
    static int force = -1;                                      /* EL71_PM_ADB_GUARD=force: also with USB (tests) */
    if (force < 0) force = getenv("EL71_PM_ADB_GUARD") && !strcmp(getenv("EL71_PM_ADB_GUARD"), "force");
    if (force) return false;
    static int fails;
    char b[16] = "";
    int fd = open("/sys/class/android_usb/android0/state", O_RDONLY | O_CLOEXEC);
    ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
    if (fd >= 0) close(fd);
    if (n <= 0) return ++fails > 3;                             /* no such file (PC): treat as connected = no guard */
    b[n] = 0;
    return !strncmp(b, "CONFIGURED", 10);
}
static void adb_guard_want(bool on)
{
    static int last = -1;
    if (adb_port() <= 0 || (int)on == last) return;
    last = on;
    pthread_mutex_lock(&wf_mu);
    ag_want = on;
    pthread_cond_signal(&wf_cv);
    pthread_mutex_unlock(&wf_mu);
}
/* run iptables / ip6tables with the guard rule: op "-C" check, "-I" insert, "-D" delete; exit status (-1: no binary) */
static int ipt(const char *bin, const char *op)
{
    char port[12];
    snprintf(port, sizeof port, "%d", adb_port());
    char *argv[] = { (char *)bin, (char *)"-w", (char *)op, (char *)"INPUT", (char *)"-p", (char *)"tcp", (char *)"--dport", port,
                     (char *)"-j", (char *)"REJECT", (char *)"--reject-with", (char *)"tcp-reset", NULL };
    if (access(bin, X_OK)) return -1;
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_addopen(&fa, 1, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
    extern char **environ;
    pid_t p;
    int st = -1;
    /* posix_spawn (vfork-like), as gsm/voicepath.c: a fork() of the whole runner stalls the guest */
    if (posix_spawn(&p, bin, &fa, NULL, argv, environ) == 0 && waitpid(p, &st, 0) == p && WIFEXITED(st)) st = WEXITSTATUS(st);
    else st = -1;
    posix_spawn_file_actions_destroy(&fa);
    return st;
}
static void adb_guard(bool on)
{
    static int logged;
    static const char *const bins[2] = { "/system/bin/iptables", "/system/bin/ip6tables" };
    int bad = 0, done = 0;
    for (int i = 0; i < 2; i++) {
        if (on) {
            int c = ipt(bins[i], "-C");
            if (c < 0) continue;
            done++;
            if (c != 0 && ipt(bins[i], "-I")) bad++;
        } else {
            for (int k = 0; k < 4 && ipt(bins[i], "-D") == 0; k++) done++;   /* (stale duplicates after a kill -9) */
        }
    }
    if (logged < 40 && (on || done)) {
        logged++;
        LOGI("pm", "Wi-Fi adb (tcp %d): %s%s", adb_port(), on ? "refused while EL71 idles (no USB host)" : "allowed again",
             bad ? " (iptables failed)" : "");
    }
}

static void wifi_filters(bool on)
{
    static int state = -1, logged;
    if (!env_int("EL71_PM_WIFI_FILTER", 1) || state == (int)on) return;
    int bad = 0;
    if (on) {
        for (int i = 0; i < 4; i++) { char c[40]; snprintf(c, sizeof c, "DRIVER RXFILTER-ADD %d", i); bad += wpa_cmd(c) != 0; }
        bad += wpa_cmd("DRIVER RXFILTER-START") != 0;
        bad += wpa_cmd("DRIVER SETSUSPENDMODE 1") != 0;
    } else {
        bad += wpa_cmd("DRIVER SETSUSPENDMODE 0") != 0;
        bad += wpa_cmd("DRIVER RXFILTER-STOP") != 0;
        for (int i = 0; i < 4; i++) { char c[40]; snprintf(c, sizeof c, "DRIVER RXFILTER-REMOVE %d", i); bad += wpa_cmd(c) != 0; }
    }
    state = on;
    if (logged < 6) { logged++; LOGI("pm", "Wi-Fi RX filters %s%s", on ? "on (EL71 idle)" : "off (EL71 busy)", bad ? " (some commands failed)" : ""); }
}

/* Wi-Fi WoWLAN before each suspend attempt (EL71_PM_WOWLAN=any (default: with the RX filters below = wake on unicast
 * to the phone) | magic (only a magic packet: most saving, as KaiOS's wowlan_triggers) | off).  Without a WoWLAN config
 * cfg80211 disconnects the link at suspend and the WCNSS (prima) driver then refuses it ("do not allow APPS power
 * collapse-pmcState = 1", "a000000.qcom,wcnss-wlan failed to suspend: error -1": phone 2026-12-11, 31 of 31 attempts).
 * KaiOS normally has it set by its Wi-Fi stack; with b2g stopped nobody does.  Either trigger keeps the link
 * associated in suspend (EL71's internet works again right after a wake-up); "any" also wakes for every received
 * frame (phone: ~250 Wi-Fi wake-ups in 7 min), "magic" only for a magic packet, like KaiOS standby. */
struct nlm { struct nlmsghdr n; struct genlmsghdr g; char buf[256]; };
static int nla_put_(struct nlm *m, int type, const void *d, int len)
{
    struct nlattr *a = (struct nlattr *)((char *)m + NLMSG_ALIGN(m->n.nlmsg_len));
    a->nla_type = (uint16_t)type;
    a->nla_len = (uint16_t)(NLA_HDRLEN + len);
    if (len) memcpy((char *)a + NLA_HDRLEN, d, (size_t)len);
    m->n.nlmsg_len = NLMSG_ALIGN(m->n.nlmsg_len) + NLA_ALIGN(a->nla_len);
    return (int)((char *)a - (char *)m);
}
static int wowlan_set(void)
{
    static int mode = -1;                          /* 0 off, 1 any, 3 magic packet */
    if (mode < 0) {
        const char *e = getenv("EL71_PM_WOWLAN");
        mode = !e || !*e || !strcmp(e, "any") ? 1 : !strcmp(e, "magic") ? 3 : 0;
    }
    if (!mode) return 0;
    int phy = -1;
    DIR *d = opendir("/sys/class/ieee80211");
    struct dirent *de;
    while (d && (de = readdir(d)))
        if (de->d_name[0] != '.') {
            char p[300], b[16];
            snprintf(p, sizeof p, "/sys/class/ieee80211/%s/index", de->d_name);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
            if (fd >= 0) close(fd);
            if (n > 0) { b[n] = 0; phy = atoi(b); break; }
        }
    if (d) closedir(d);
    if (phy < 0) return -1;                         /* no Wi-Fi */
    int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_GENERIC);
    if (fd < 0) return -1;
    struct timeval tv = { 1, 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    struct sockaddr_nl sa = { .nl_family = AF_NETLINK };
    struct nlm m;
    char rb[2048];
    int rc = -1, fam = -1;
    if (bind(fd, (struct sockaddr *)&sa, sizeof sa)) goto out;
    memset(&m, 0, sizeof m);
    m.n.nlmsg_len = NLMSG_LENGTH(GENL_HDRLEN);
    m.n.nlmsg_type = GENL_ID_CTRL;
    m.n.nlmsg_flags = NLM_F_REQUEST;
    m.g.cmd = CTRL_CMD_GETFAMILY;
    m.g.version = 1;
    nla_put_(&m, CTRL_ATTR_FAMILY_NAME, "nl80211", 8);
    if (send(fd, &m, m.n.nlmsg_len, 0) < 0) goto out;
    ssize_t n = recv(fd, rb, sizeof rb, 0);
    for (char *q = rb + NLMSG_LENGTH(GENL_HDRLEN); n > 0 && q + NLA_HDRLEN <= rb + n;) {
        struct nlattr *a = (struct nlattr *)q;
        if (a->nla_len < NLA_HDRLEN) break;
        if (a->nla_type == CTRL_ATTR_FAMILY_ID) fam = *(uint16_t *)(q + NLA_HDRLEN);
        q += NLA_ALIGN(a->nla_len);
    }
    if (fam < 0) goto out;
    memset(&m, 0, sizeof m);
    m.n.nlmsg_len = NLMSG_LENGTH(GENL_HDRLEN);
    m.n.nlmsg_type = (uint16_t)fam;
    m.n.nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
    m.g.cmd = 74;                                   /* NL80211_CMD_SET_WOWLAN */
    uint32_t ph = (uint32_t)phy;
    nla_put_(&m, 1, &ph, 4);                        /* NL80211_ATTR_WIPHY */
    int off = nla_put_(&m, 117 | NLA_F_NESTED, NULL, 0);   /* NL80211_ATTR_WOWLAN_TRIGGERS */
    nla_put_(&m, mode, NULL, 0);                    /* NL80211_WOWLAN_TRIG_ANY / _MAGIC_PKT (flags) */
    ((struct nlattr *)((char *)&m + off))->nla_len = (uint16_t)(m.n.nlmsg_len - off);
    if (send(fd, &m, m.n.nlmsg_len, 0) < 0) goto out;
    n = recv(fd, rb, sizeof rb, 0);
    struct nlmsghdr *h = (struct nlmsghdr *)rb;
    if (n >= (ssize_t)NLMSG_LENGTH(sizeof(struct nlmsgerr)) && h->nlmsg_type == NLMSG_ERROR)
        rc = ((struct nlmsgerr *)NLMSG_DATA(h))->error;
out:
    close(fd);
    static int logged = 99;
    if (rc != logged) { LOGI("pm", "Wi-Fi WoWLAN (phy %d) %s: %s", phy, mode == 1 ? "any" : "magic packet", rc ? strerror(-rc) : "set"); logged = rc; }
    return rc;
}
static void *autosleep_thread(void *arg)
{
    (void)arg;
    char cnt[32], p[192];
    unsigned backoff = 0;
    for (;;) {
        if (__atomic_load_n(&pm.held, __ATOMIC_SEQ_CST) != 0) { usleep(500000); continue; }
        wowlan_set();                                       /* EL71 idle: WoWLAN for the coming suspend */
        snprintf(p, sizeof p, "%s/wakeup_count", pm.dir);
        int fd = open(p, O_RDONLY | O_CLOEXEC);
        if (fd < 0) { LOGW("pm", "autosleep: %s: %s, stopped", p, strerror(errno)); return NULL; }
        ssize_t n = read(fd, cnt, sizeof cnt - 1);           /* blocks while wakeup events are in progress */
        close(fd);
        if (n <= 0) { sleep(1); continue; }
        cnt[n] = 0;
        if (__atomic_load_n(&pm.held, __ATOMIC_SEQ_CST) == 1) { usleep(200000); continue; }
        int rc = sysfs_write("wakeup_count", cnt);
        if (rc == 0) rc = sysfs_write("state", "mem");
        if (rc == 0) { as_ok++; backoff = 0; continue; }
        as_fail++;
        backoff = backoff ? (backoff * 2 > 60 ? 60 : backoff * 2) : 1;
        LOGD("pm", "autosleep: attempt failed (%s), next in %u s", strerror(errno), backoff);
        sleep(backoff);
    }
    return NULL;
}

static void stats(int lvl)
{
    uint64_t held = pm.held_ns + (pm.held == 1 ? host_now_ns() - pm.held_since : 0);
    log_msg(lvl, "pm", "held %.0f s of %.0f s awake (%llu holds, %llu releases), wake events %llu (timed locks %llu), "
            "wake alarms %llu, power-supply uevents %llu; resumes %llu, suspended %.0f s, RTC +%llu s; autosleep %llu ok "
            "%llu failed; busy now %02x",
            held / 1e9, (host_now_ns() - pm.start) / 1e9, (unsigned long long)pm.holds, (unsigned long long)pm.releases,
            (unsigned long long)pm.events, (unsigned long long)pm.evt_locks, (unsigned long long)pm.alarms,
            (unsigned long long)pm.uevents, (unsigned long long)pm.resumes, pm.susp_ns / 1e9,
            (unsigned long long)rtc_suspend_secs, (unsigned long long)as_ok, (unsigned long long)as_fail, pm.busy_bits);
}

static void stats_cb(void *o) { (void)o; stats(LOG_INFO); }
/* exit: take the session lock again, so the system stays up while runh.sh restores KaiOS (it releases it then) */
static void pm_fini(void)
{
    if (!pm.on) return;
    stats(LOG_INFO);
    if (pm.held != 1 && sysfs_write("wake_lock", pm.wl) == 0) LOGI("pm", "exit: wakelock %s held for the KaiOS restore", pm.wl);
    if (env_int("EL71_PM_WIFI_FILTER", 1)) wifi_filters(false);      /* KaiOS gets its Wi-Fi back unfiltered */
    if (adb_port() > 0) adb_guard(false);                               /* Wi-Fi adb open again */
}

/* EL71_PM_DIAG=S: every S seconds, the firmware's own sleep state (idle task pm block SRAM 0x81030, research
 * radio/SLEEP-PRIORITY.md): sleep level, idle loops, last frames-to-next, peripheral mask, WFI kinds, and the head of
 * the Nucleus active timer list (TMD_Active_Timers_List A8E2A564: type, remaining (delta), owner) */
extern uint64_t vcpu_wfi_kind[4];
uint32_t irq_sleep_caller(uint32_t tcb, uint32_t *ticks);
static void diag_cb(void *o)
{
    (void)o;
    static uint32_t last_loops;
    static uint64_t last_k[4];
    uint32_t pmb = 0x81030, l54 = nu_rd(pmb + 0x54), loops = nu_rd(pmb + 0x58), n60 = nu_rd(pmb + 0x60), r64 = nu_rd(pmb + 0x64);
    char tl[1400];
    int o2 = 0;
    uint32_t t = nu_rd(0xA8E2A564);
    for (int i = 0; t && i < 6 && o2 < (int)sizeof tl - 140; i++) {
        uint32_t type = nu_rd(t), rem = nu_rd(t + 4), info = nu_rd(t + 8);
        char nm[12] = "";
        uint32_t sl = 0, slt = 0;
        if (type == 0 && info) { nu_thread_name(info, nm); sl = irq_sleep_caller(info, &slt); }
        if (type == 0)
            o2 += snprintf(tl + o2, sizeof tl - (size_t)o2, " [T %u %s sleep(%u) lr %08x]", rem, nm, slt, sl);
        else
            o2 += snprintf(tl + o2, sizeof tl - (size_t)o2, " [A %u %08x: %08x %08x %08x %08x %08x %08x %08x %08x %08x]", rem, info,
                           nu_rd(info + 0x0c), nu_rd(info + 0x10), nu_rd(info + 0x14), nu_rd(info + 0x18), nu_rd(info + 0x1c),
                           nu_rd(info + 0x20), nu_rd(info + 0x24), nu_rd(info + 0x28), nu_rd(info + 0x2c));
        t = nu_rd(t + 0xC);
        if (t == nu_rd(0xA8E2A564)) break;
    }
    LOGI("pm", "diag: level %u loops +%u n60 %u r64 %d mask %08x wfi %llu deep %llu deeppre %llu frames %llu; TMD clk %u "
         "timer %u state %u start %u list%s", l54 & 0xFF, loops - last_loops, n60, (int)r64, nu_rd(0xA8D956FC),
         (unsigned long long)(vcpu_wfi_kind[0] - last_k[0]), (unsigned long long)(vcpu_wfi_kind[1] - last_k[1]),
         (unsigned long long)(vcpu_wfi_kind[2] - last_k[2]), (unsigned long long)(vcpu_wfi_kind[3] - last_k[3]),
         nu_rd(0xA8E2A574), nu_rd(0xA8E2A57C), nu_rd(0xA8E2A580), nu_rd(0xA8E2A578), tl);
    last_loops = loops;
    memcpy(last_k, vcpu_wfi_kind, sizeof last_k);
}

static int env_int(const char *n, int d) { const char *e = getenv(n); return e && *e ? atoi(e) : d; }

static int pm_init(void)
{
    int dg = env_int("EL71_PM_DIAG", 0);
    if (dg > 0) htimer_periodic(htimer_new("pm-diag", diag_cb, NULL), (uint64_t)dg * 1000000000ull);
    const char *e = getenv("EL71_SUSPEND");
    snprintf(pm.dir, sizeof pm.dir, "%s", getenv("EL71_PM_SYSFS") ? getenv("EL71_PM_SYSFS") : "/sys/power");
    if (e && *e && strcmp(e, "1")) return 0;                       /* EL71_SUSPEND=0: off */
    if (!e || !*e) {                                                /* default: on where the wakelock file is ours */
        char p[192];
        snprintf(p, sizeof p, "%s/wake_lock", pm.dir);
        if (g_opts.vtime || access(p, W_OK)) return 0;
    }
    snprintf(pm.wl, sizeof pm.wl, "%s", getenv("EL71_PM_WL") ? getenv("EL71_PM_WL") : "el71n");
    snprintf(pm.evt, sizeof pm.evt, "%s_evt", pm.wl);
    pm.boot_s = env_int("EL71_PM_BOOT_S", 180);
    pm.event_s = env_int("EL71_PM_EVENT_S", 15);
    pm.grace_s = env_int("EL71_PM_GRACE_S", 15);
    pm.early_s = env_int("EL71_PM_ALARM_EARLY_S", 3);
    pm.start = pm.last_busy = host_now_ns();
    pm.on = true;
    pm.tfd = timerfd_create(CLOCK_BOOTTIME_ALARM, TFD_CLOEXEC | TFD_NONBLOCK);
    if (pm.tfd < 0) {
        LOGW("pm", "timerfd CLOCK_BOOTTIME_ALARM: %s: no wake alarm (EL71 alarms only fire while awake)", strerror(errno));
    } else {
        pm.ep = epoll_create1(EPOLL_CLOEXEC);
        struct epoll_event ev = { .events = EPOLLIN | EPOLLWAKEUP, .data.fd = pm.tfd };
        if (pm.ep < 0 || epoll_ctl(pm.ep, EPOLL_CTL_ADD, pm.tfd, &ev)) {
            LOGW("pm", "wake alarm epoll: %s", strerror(errno));
            close(pm.tfd);
            pm.tfd = -1;
        }
    }
    /* charger plug / unplug via kernel uevents: OFF by default (EL71_PM_UEVENT=1).  Phone 2026-12-11: every resume
     * sends battery uevents, and the EPOLLWAKEUP on this socket turned each into a new wakeup event (506 wake-ups in
     * 7 min).  The charger interrupt wakes the system by itself; hwlink.c (--hw) takes pm_activity on the change. */
    if (pm.ep >= 0 && env_int("EL71_PM_UEVENT", 0) && !getenv("EL71_PM_NO_UEVENT")) {
        pm.uev = socket(AF_NETLINK, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_KOBJECT_UEVENT);
        struct sockaddr_nl sa = { .nl_family = AF_NETLINK, .nl_groups = 1 };
        struct epoll_event ev = { .events = EPOLLIN | EPOLLWAKEUP, .data.fd = pm.uev };
        if (pm.uev < 0 || bind(pm.uev, (struct sockaddr *)&sa, sizeof sa) || epoll_ctl(pm.ep, EPOLL_CTL_ADD, pm.uev, &ev)) {
            LOGW("pm", "power-supply uevents: %s (charger plug wakes only via the hw poll)", strerror(errno));
            if (pm.uev >= 0) close(pm.uev);
            pm.uev = -1;
        }
    }
    if (pm.ep >= 0 && (pm.tfd >= 0 || pm.uev >= 0) && ipc_spawn("pm", pm_thread, NULL)) {
        LOGW("pm", "pm thread: %s", strerror(errno));
        if (pm.tfd >= 0) close(pm.tfd);
        pm.tfd = -1;
    }
    if (adb_port() > 0 && !pm_test_no_ext) adb_guard(false);         /* a rule left by a killed runner */
    if ((env_int("EL71_PM_WIFI_FILTER", 1) || adb_port() > 0) && ipc_spawn("pm-wifi", wifi_thread, NULL))
        LOGW("pm", "pm-wifi thread: %s", strerror(errno));
    if (env_int("EL71_PM_AUTOSLEEP", 1) && ipc_spawn("pm-sleep", autosleep_thread, NULL))
        LOGW("pm", "autosleep thread: %s", strerror(errno));
    pm.tick = htimer_new("pm", tick, NULL);
    htimer_periodic(pm.tick, 1000000000ull);
    htimer_periodic(htimer_new("pm-stats", stats_cb, NULL), 60000000000ull);
    at_exit_hook(pm_fini);
    LOGI("pm", "suspend allowed while EL71 idles: wakelock %s/%s only while busy (boot %d s, event %d s, grace %d s), "
         "wake alarm %s, charger uevents %s", pm.dir, pm.wl, pm.boot_s, pm.event_s, pm.grace_s, pm.tfd >= 0 ? "on" : "off",
         pm.uev >= 0 ? "on" : "off");
    tick(NULL);
    return 0;
}

/* unit tests (tests/test_pm.c): start the manager with the current environment, run one tick, held state */
int pm_test_init(void) { pm_test_no_ext = true; return pm_init(); }
void pm_test_tick(void) { tick(NULL); }
int pm_test_held(void) { return pm.held; }

EL71_DEVICE(pm, .init = pm_init, .fini = NULL, .prio = 90);
