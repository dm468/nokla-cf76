/* vic.h — PMB8876 VIC F2800000 (port of pmb887x-emu vic.c, GPL-2.0) and host-side IRQ delivery (M1-T5,
 * DESIGN §4.3, §4.6).
 *
 * VIC model (dev/vic.c): line levels come from irq.h (irq_set/irq_raise; it registers itself as the controller).
 * Priority per line from CON 0x30+4n (written by A05485E0: prio bits 0-3, 0x100 = FIQ); a line with priority 0
 * never fires.  Nesting frames as in emu: taking an IRQ (VIC_IRQ_CURRENT read or vic_take()) pushes a frame with
 * the line's priority, which masks equal/lower priorities until VIC_IRQ_ACK (vic_ack()).
 *
 * IRQ entry is done by the host (irqdeliver.c), never by the ITCM vector 0x1C8:
 *   type (DTCM 0x2E38[n]) 1 -> handler 0x2ED8[n](n) in IRQ mode on the IRQ stack, ACK, resume;
 *                         2 -> nu_irq_enter, handler(n) in SYS|I on the system stack, ACK, nu_irq_exit;
 *                         3 -> ACK, C tick (D §1.4), nu_irq_enter, Siemens tick hook ITCM 0x67C (flash copy),
 *                              Activate_HISR(TMD_HISR) if a timer/time slice expired, nu_irq_exit;
 *                         0 -> FIQ-only line taken as IRQ: stop.
 *   Delivery: asynchronously (SIGRTMIN to thread F; guest pc in firmware code, no HLE stub running, vcpsr.I == 0,
 *   not --sync-irq-only) or at safe points (vcpu_irq_poll from vcpu.c/nucleus.c, WFI).
 * Tick gate: after a tick (type 3) the tick line is held until no HISR is pending any more (the scheduler dispatched
 * a task or went idle), so a slow host stretches time instead of letting ticks overrun the L1 frame HISR H_GSMFRM
 * (A0984EAE SExits "frame handler re-entered"); queued ticks are delivered afterwards (tpu.c backlog).
 * EL71_TICK_GATE=0 disables it.
 * Thread H (irqdeliver.c) sleeps in epoll on a timerfd armed to the earliest htimer deadline and kicks F. */
#pragma once
#include "el71.h"

#define VIC_NLINES 170

/* ---- VIC model (thread F) ---- */
int  vic_pending(void);          /* highest pending unmasked IRQ line, -1 if none (also safe to read from thread H) */
int  vic_take(void);             /* = read VIC_IRQ_CURRENT: push nesting frame, return line (-1 if none) */
void vic_ack(void);              /* = write VIC_IRQ_ACK */
unsigned vic_priority(unsigned n);
bool vic_is_fiq(unsigned n);
unsigned vic_depth(void);
uint64_t vic_taken_count(unsigned n);
/* host-side hold of one line (not hardware): a held line is never selected; used for the tick gate */
void vic_hold(unsigned n, bool hold);
bool vic_held(unsigned n);

/* ---- delivery layer (irqdeliver.c) ---- */
typedef struct irq_stats {
    uint64_t taken, taken_async, taken_sync;   /* IRQ entries */
    uint64_t sig_total;                        /* SIGRTMIN received by F */
    uint64_t sig_deferred;                     /* pc in host code / HLE stub / outside firmware code */
    uint64_t sig_waited;                       /* taken synchronously in vcpu_wait_event (sigtimedwait, M2-T2) */
    uint64_t sig_masked;                       /* pc in firmware code but vcpsr.I == 1 (delivered later) */
    uint64_t async_with_i;                     /* MUST stay 0: async entry found vcpsr.I == 1 (journal) */
    uint64_t ticks;                            /* type-3 entries */
    uint64_t hisr_activations;                 /* tick -> Activate_HISR(TMD_HISR) */
    uint64_t kicks, resends, wakeups;          /* thread H */
    uint64_t robust_saves;                     /* IRQ with no current thread outside the scheduler */
} irq_stats_t;
extern irq_stats_t irq_stats;

/* Enter the highest pending IRQ into r (r = interrupted context, vcpu I must be 0).  Returns true if r was
 * redirected.  Used by vcpu_irq_poll and the async path; exported for tests. */
bool irq_take(cpu_regs_t *r, bool async);
/* Thread F: publish the earliest htimer deadline to thread H (called after timer list changes). */
void irq_timers_changed(void);
/* virtual time (--vtime): host_now_ns() uses it when enabled */
uint64_t vtime_now_ns(void);
/* firmware code range test used for async delivery */
bool irq_guest_code_pc(uint32_t pc);
