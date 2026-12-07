/* Forced first include of every bt-pan-fw source (-include): firmware calls by constant address
 * instead of ElfLoader's function library, and replacements for what only ElfPack provides. */
#ifndef FWGLUE_H
#define FWGLUE_H
#include "fw_swi.h"
#include <swilib.h>

/* ElfPack's SUBPROC (its helper process) -> our own BTPAN process runs f(a, b) (main.c) */
__attribute__((long_call)) void app_subproc(void *f, void *a, void *b); /* main.c (the image calls it too) */
#define SUBPROC(...) SUBPROC_(__VA_ARGS__, 0, 0)
#define SUBPROC_(f, a, b, ...) app_subproc((void *)(f), (void *)(a), (void *)(b))

/* debug build (make log): PLOG(fmt, ...) appends a line to 4:\\btpan.log (or 0:\\btpan.log); GBS processes
 * only (MMI, BTPAN), never from the BT task's callbacks. Empty otherwise. */
#ifdef PAN_LOG
__attribute__((long_call)) void pan_log(const char *s); /* main.c */
#define PLOG(...) do { char plog_b_[140]; snprintf(plog_b_, sizeof(plog_b_), __VA_ARGS__); pan_log(plog_b_); } while (0)
/* timings (debug log only): the system timer STM_TIM0, free running, 26 MHz / RMC (as the radio's dbg profile) */
#define PAN_STM() (*(volatile uint32_t *)0xF4B00010u)
static inline unsigned pan_stm_us(uint32_t d) {
	unsigned rmc = (*(volatile uint32_t *)0xF4B00000u >> 8) & 0xffu;

	return (unsigned)((unsigned long long)d * (rmc ? rmc : 1u) / 26u);
}
/* one kind of work: count, busy time, longest, and post -> start wait */
struct pan_tstat {
	uint32_t n, us, max_us, wait_us, wait_max_us;
};
static inline void pan_tstat_add(struct pan_tstat *t, uint32_t posted, uint32_t t0, uint32_t t1) {
	unsigned us = pan_stm_us(t1 - t0);

	t->n++;
	t->us += us;
	if (us > t->max_us)
		t->max_us = us;
	if (posted) {
		us = pan_stm_us(t0 - posted);
		t->wait_us += us;
		if (us > t->wait_max_us)
			t->wait_max_us = us;
	}
}
#else
#define PLOG(...) do { } while (0)
#endif
#endif
