/* tests/test_pm.c — power: htimer_post (cross-thread wake of thread F's timers), RTC catch-up after a host
 * suspend (dev/rtc.c rtc_add_suspended_ns), RTC alarm lead time for the wake alarm (rtc_alarm_in_s). */
#include <pthread.h>
#include "test.h"
#include "dev.h"
#include "timers.h"
#include "cpu_regs.h"

void rtc_add_suspended_ns(uint64_t ns);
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
