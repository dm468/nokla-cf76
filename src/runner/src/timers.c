/* timers.c — deadline list for device models (timers.h).  Thread F only; thread H (T5) just sleeps until
 * timers_next_deadline() and kicks F. */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include "timers.h"
#include "log.h"

struct htimer {
    const char *name;
    htimer_cb cb;
    void *opaque;
    uint64_t deadline, period;
    bool active;
    uint64_t fired, mon_fired;
    volatile int posted;        /* htimer_post() from another thread: run cb at F's next safe point */
    struct htimer *next_all;
};
static htimer_t *all;

/* M1-T5: --vtime time base (irqdeliver.c) and "deadline list changed" notification for thread H */
uint64_t vtime_now_ns(void);
__attribute__((weak)) void timers_on_change(void) {}
/* power: wake thread F from another thread (irqdeliver.c: kick flag + SIGRTMIN); weak no-op for unit tests */
__attribute__((weak)) void timers_wake_f(void) {}
static volatile int posted_any;

uint64_t host_now_ns(void)
{
    if (g_opts.vtime) return vtime_now_ns();
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + t.tv_nsec;
}

htimer_t *htimer_new(const char *name, htimer_cb cb, void *opaque)
{
    htimer_t *t = calloc(1, sizeof *t);
    t->name = name;
    t->cb = cb;
    t->opaque = opaque;
    t->next_all = all;
    all = t;
    return t;
}

void htimer_mod(htimer_t *t, uint64_t deadline_ns) { t->deadline = deadline_ns; t->period = 0; t->active = true; timers_on_change(); }
void htimer_mod_in(htimer_t *t, uint64_t d) { htimer_mod(t, host_now_ns() + d); }
void htimer_periodic(htimer_t *t, uint64_t p)
{
    if (!p) { htimer_stop(t); return; }
    t->period = p;
    t->deadline = host_now_ns() + p;
    t->active = true;
    timers_on_change();
}
void htimer_periodic_at(htimer_t *t, uint64_t first, uint64_t p)   /* M1-T5 */
{
    if (!p) { htimer_mod(t, first); return; }
    t->period = p;
    t->deadline = first;
    t->active = true;
    timers_on_change();
}
void htimer_stop(htimer_t *t) { t->active = false; }
bool htimer_active(const htimer_t *t) { return t->active; }

void htimer_free(htimer_t *t)
{
    for (htimer_t **p = &all; *p; p = &(*p)->next_all)
        if (*p == t) { *p = t->next_all; break; }
    free(t);
}

uint64_t timers_next_deadline(void)
{
    uint64_t d = UINT64_MAX;
    for (htimer_t *t = all; t; t = t->next_all)
        if (t->active && t->deadline < d) d = t->deadline;
    return d;
}

void htimer_post(htimer_t *t)
{
    __atomic_store_n(&t->posted, 1, __ATOMIC_SEQ_CST);
    __atomic_store_n(&posted_any, 1, __ATOMIC_SEQ_CST);
    timers_wake_f();
}

bool timers_posted(void) { return __atomic_load_n(&posted_any, __ATOMIC_SEQ_CST) != 0; }

int timers_run_due(void)
{
    uint64_t now = host_now_ns();
    int n = 0;
    if (__atomic_exchange_n(&posted_any, 0, __ATOMIC_SEQ_CST))
        for (htimer_t *t = all; t; t = t->next_all)
            if (__atomic_exchange_n(&t->posted, 0, __ATOMIC_SEQ_CST)) { t->fired++; n++; t->cb(t->opaque); }
    for (htimer_t *t = all; t; t = t->next_all) {
        if (!t->active || t->deadline > now) continue;
        if (t->period) t->deadline += t->period;   /* keeps phase; a late timer fires again on the next call */
        else t->active = false;
        t->fired++;
        n++;
        t->cb(t->opaque);
    }
    if (n) timers_on_change();
    return n;
}

/* power census (EL71_TIMER_STATS=1, irqdeliver.c monitor): the busiest timers since the last call */
int timers_census(char *buf, int len, double secs)
{
    int o = 0;
    buf[0] = 0;
    for (int k = 0; k < 8; k++) {
        htimer_t *best = NULL;
        uint64_t bn = 0;
        for (htimer_t *t = all; t; t = t->next_all)
            if (t->fired - t->mon_fired > bn) { bn = t->fired - t->mon_fired; best = t; }
        if (!best) break;
        if (o < len) o += snprintf(buf + o, (size_t)(len - o), "%s%s %.0f/s", o ? ", " : "", best->name, bn / secs);
        best->mon_fired = best->fired;
    }
    for (htimer_t *t = all; t; t = t->next_all) t->mon_fired = t->fired;
    return o;
}
