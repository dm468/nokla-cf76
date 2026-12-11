/* timers.h — host-driven timed events for device models (replaces QEMUTimer, DESIGN §4.6).
 * Time base: host_now_ns() = CLOCK_MONOTONIC ns (later --vtime may substitute virtual time; models must only
 * use host_now_ns(), never clock_gettime directly).
 * Callbacks run on thread F at safe points (timers_run_due(): WFI, after traps / HLE returns, IRQ delivery),
 * never concurrently with guest code or other device code, so they may touch device state and call irq_raise.
 * Thread H (T5) only waits for timers_next_deadline() and kicks F; it never runs callbacks. */
#pragma once
#include "el71.h"

typedef struct htimer htimer_t;
typedef void (*htimer_cb)(void *opaque);

uint64_t host_now_ns(void);

htimer_t *htimer_new(const char *name, htimer_cb cb, void *opaque);
void htimer_mod(htimer_t *t, uint64_t deadline_ns);          /* one-shot at absolute time */
void htimer_mod_in(htimer_t *t, uint64_t delta_ns);          /* one-shot relative to now */
void htimer_periodic(htimer_t *t, uint64_t period_ns);       /* first expiry now+period, then every period */
void htimer_periodic_at(htimer_t *t, uint64_t first_ns, uint64_t period_ns);   /* first expiry at an absolute time */
void htimer_stop(htimer_t *t);
bool htimer_active(const htimer_t *t);
void htimer_free(htimer_t *t);

/* Any thread: run t's callback on thread F at its next safe point (wakes F: idle waits end).  The timer's own
 * deadline is not changed.  Lets devices with host reader threads block instead of polling with a short tick. */
void htimer_post(htimer_t *t);
bool timers_posted(void);
int  timers_census(char *buf, int len, double secs);   /* "name N/s, ..." busiest timers since the last call */

uint64_t timers_next_deadline(void);   /* UINT64_MAX if none */
int  timers_run_due(void);             /* thread F only; returns callbacks run */
/* Periodic timers that fell behind fire once per call and keep their phase (ticks accumulate, no loss). */
