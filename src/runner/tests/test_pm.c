/* tests/test_pm.c — power: htimer_post (cross-thread wake of thread F's timers), RTC catch-up after a host
 * suspend (dev/rtc.c rtc_add_suspended_ns), RTC alarm lead time for the wake alarm (rtc_alarm_in_s). */
#include <pthread.h>
#include "test.h"
#include "dev.h"
#include "timers.h"
#include "cpu_regs.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>

void rtc_add_suspended_ns(uint64_t ns);
int pm_test_init(void);
void pm_test_tick(void);
int pm_test_held(void);
bool pm_enabled(void);
void pm_activity(const char *why);
int64_t rtc_alarm_in_s(void);

static int posted_runs;
static void posted_cb(void *o) { (void)o; posted_runs++; }
static void *poster(void *arg) { htimer_post((htimer_t *)arg); return NULL; }

TEST(pm_htimer_post)
{
    htimer_t *t = htimer_new("test-post", posted_cb, NULL);
    htimer_mod_in(t, 3600ull * 1000000000ull);      /* far deadline: only the post may run it */
    posted_runs = 0;
    pthread_t th;
    pthread_create(&th, NULL, poster, t);
    pthread_join(th, NULL);
    CHECK(timers_posted());
    timers_run_due();
    CHECK_EQ(posted_runs, 1);
    CHECK(!timers_posted());
    CHECK(htimer_active(t));                        /* its own deadline is untouched */
    timers_run_due();
    CHECK_EQ(posted_runs, 1);                       /* one post = one run */
    htimer_stop(t);
    htimer_free(t);
}

static uint32_t rtc_rd(uint32_t off) { const mmio_region_t *r = mmio_find(PMB8876_RTC_BASE); return r->ops->read(r->opaque, off, 4); }
static void rtc_wr(uint32_t off, uint32_t v) { const mmio_region_t *r = mmio_find(PMB8876_RTC_BASE); r->ops->write(r->opaque, off, v, 4); }

TEST(pm_rtc_suspend_catchup)
{
    CHECK(mmio_find(PMB8876_RTC_BASE) != NULL);
    uint32_t isnc0 = rtc_rd(RTC_ISNC);
    rtc_wr(RTC_ISNC, 0);                            /* clear all requests and enables */
    uint32_t c0 = rtc_rd(RTC_CNT);
    rtc_wr(RTC_ALARM, c0 + 100);
    rtc_wr(RTC_ISNC, RTC_ISNC_ALARMIE);
    int64_t in = rtc_alarm_in_s();
    CHECK(in >= 99 && in <= 101);
    /* 50.5 s suspended: +50 s, no alarm yet */
    rtc_add_suspended_ns(50500000000ull);
    uint32_t c1 = rtc_rd(RTC_CNT);
    CHECK(c1 - c0 >= 50 && c1 - c0 <= 51);
    CHECK(!(rtc_rd(RTC_ISNC) & RTC_ISNC_ALARMIR));
    /* 0.5 s more completes a second (fraction kept), then 3 h: the alarm compare inside the gap raises its request */
    rtc_add_suspended_ns(500000000ull);
    CHECK(rtc_rd(RTC_CNT) - c1 >= 1);
    rtc_add_suspended_ns(3ull * 3600 * 1000000000ull);
    uint32_t c2 = rtc_rd(RTC_CNT);
    CHECK(c2 - c0 >= 3 * 3600 + 51 && c2 - c0 <= 3 * 3600 + 53);
    CHECK(rtc_rd(RTC_ISNC) & RTC_ISNC_ALARMIR);
    CHECK_EQ(rtc_alarm_in_s(), -1);                 /* alarm passed */
    /* restore: no alarm, old enables */
    rtc_wr(RTC_ALARM, 0xFFFFFFFFu);
    rtc_wr(RTC_ISNC, 0);
    rtc_wr(RTC_ISNC, isnc0);
    rtc_wr(RTC_CNT, c0);
}

/* wakelock accounting of dev/pm.c against a fake /sys/power: idle -> released, wake event -> timed "<WL>_evt" lock at
 * once, then the session lock is held while the event window lasts; at the end of the window released again */
static void rdfile(const char *dir, const char *f, char *buf, int len)
{
    char p[256];
    snprintf(p, sizeof p, "%s/%s", dir, f);
    int fd = open(p, O_RDONLY);
    int n = fd >= 0 ? (int)read(fd, buf, (size_t)len - 1) : 0;
    if (fd >= 0) close(fd);
    buf[n > 0 ? n : 0] = 0;
}
static void clrfile(const char *dir, const char *f)
{
    char p[256];
    snprintf(p, sizeof p, "%s/%s", dir, f);
    int fd = open(p, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) close(fd);
}

TEST(pm_wakelock_accounting)
{
    if (pm_enabled()) return;                       /* already running (not expected in unit tests) */
    char dir[] = "/tmp/el71-pmtest-XXXXXX";
    CHECK(mkdtemp(dir) != NULL);
    clrfile(dir, "wake_lock");
    clrfile(dir, "wake_unlock");
    setenv("EL71_PM_SYSFS", dir, 1);
    setenv("EL71_SUSPEND", "1", 1);
    setenv("EL71_PM_WL", "el71t", 1);
    setenv("EL71_PM_BOOT_S", "0", 1);
    setenv("EL71_PM_GRACE_S", "0", 1);
    setenv("EL71_PM_EVENT_S", "1", 1);
    setenv("EL71_PM_NO_UEVENT", "1", 1);
    setenv("EL71_PM_AUTOSLEEP", "0", 1);
    setenv("EL71_PM_WIFI_FILTER", "0", 1);
    CHECK_EQ(pm_test_init(), 0);
    CHECK(pm_enabled());
    char b[128];
    /* init ran one tick: EL71 idle (no screen, sound, call, link, cable) -> released */
    CHECK_EQ(pm_test_held(), 0);
    rdfile(dir, "wake_unlock", b, sizeof b);
    CHECK(!strncmp(b, "el71t", 5));
    /* a wake event: timed lock "<WL>_evt <ns>" at once, then held by the next tick */
    clrfile(dir, "wake_lock");
    pm_activity("test");
    rdfile(dir, "wake_lock", b, sizeof b);
    CHECK(!strcmp(b, "el71t_evt 1000000000"));
    clrfile(dir, "wake_lock");
    pm_test_tick();
    CHECK_EQ(pm_test_held(), 1);
    rdfile(dir, "wake_lock", b, sizeof b);
    CHECK(!strcmp(b, "el71t"));
    /* event window (1 s) over, grace 0: released */
    clrfile(dir, "wake_unlock");
    uint64_t t0 = host_now_ns();
    while (host_now_ns() - t0 < 1100000000ull) usleep(50000);   /* (usleep may end early on a signal) */
    pm_test_tick();
    CHECK_EQ(pm_test_held(), 0);
    rdfile(dir, "wake_unlock", b, sizeof b);
    CHECK(!strcmp(b, "el71t"));
    unsetenv("EL71_SUSPEND");
    unsetenv("EL71_PM_SYSFS");
    char cmd[128];
    snprintf(cmd, sizeof cmd, "rm -rf %s", dir);
    CHECK_EQ(system(cmd), 0);
}
