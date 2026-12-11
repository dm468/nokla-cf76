/* irqdeliver.c — virtual IRQ entry/exit, async delivery (SIGRTMIN), safe points, thread H, --vtime,
 * --sync-irq-only (DESIGN §2.1, §4.3, §4.6; vic.h).  M1-T5.
 *
 * Entry replaces the ITCM IRQ vector 0x1C8 (D §1.3) and TMT_Timer_Interrupt 0x6C8 (D §1.4):
 *   type 1: handler(n) in IRQ mode on the IRQ-mode stack, then ACK and resume the saved context;
 *   type 2: nu_irq_enter (Context_Save), handler(n) in SYS|I on the system stack, ACK, nu_irq_exit (Restore);
 *   type 3: ACK, C tick (TMD_System_Clock++, TMD_Timer / time slice), nu_irq_enter, Siemens tick hook ITCM 0x67C
 *           run from its flash copy, Activate_HISR(TMD_HISR) if something expired, nu_irq_exit.
 * Handlers return to runner-reserved HLE slots (504..507).  If no thread is current and the interrupted code is not
 * the scheduler (boot code with I=0) or the IRQ is nested, the interrupted registers are kept on a host-side record
 * stack and resumed after the handler (the firmware would schedule and lose that context).
 *
 * Async path: thread H (or any device via irq_kick) sends SIGRTMIN to thread F.  The handler only looks at the
 * interrupted pc: in firmware code with no HLE stub running it saves the registers and redirects pc to slot 504
 * (a generic stub on the host stack): that stub runs due host timers and, if vcpsr.I == 0 (and not
 * --sync-irq-only), enters the IRQ.  Otherwise (host code, stub running) the kick is remembered and resent by H
 * every ms; IRQs with I=1 are taken at the next safe point (vcpu_irq_poll) or WFI.
 * Thread H never touches firmware or device state: it sleeps on a timerfd armed to the earliest htimer deadline
 * that F publishes (irq_timers_changed), then kicks F. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <ucontext.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <poll.h>
#include <pthread.h>
#include <sys/syscall.h>
#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <sys/eventfd.h>
#include <sys/resource.h>
#include "exthp.h"
#include "vic.h"
#include "vcpu.h"
#include "nucleus.h"
#include "hle.h"
#include "trap.h"
#include "timers.h"
#include "dev.h"
#include "log.h"
#include "mem.h"
#include "baseband.h"
#include "cpu_regs.h"
#include "gbsdiag.h"

#define SLOT_ASYNC    504   /* async IRQ entry (pc redirected here by the SIGRTMIN handler) */
#define SLOT_RET_T2   505   /* type-2 handler returns here */
#define SLOT_RET_T1   506   /* type-1 handler returns here */
#define SLOT_RET_TICK 507   /* Siemens tick hook (ITCM 0x67C) returns here */

#define IRQ_TYPE_TAB  0x2E38u   /* DTCM: u8 type per line */
#define IRQ_HDL_TAB   0x2ED8u   /* DTCM: u32 handler per line */
#define ITCM_TICK_HOOK 0x67Cu
#define IRQ_EMPTY_HDL 0x7DCu    /* `bx lr` */
#define TICK_LINE     119

irq_stats_t irq_stats;

/* ---------------- host-side record stack ---------------- */
typedef struct irec {
    int n, type;
    bool saved, acked;
    cpu_regs_t regs;
    uint32_t vcpsr, irq_sp;
} irec_t;
static irec_t recs[16];
static int nrec;

/* ---------------- shared with thread H / the signal handler ---------------- */
static pid_t f_tid;
static volatile int kick_flag;          /* H -> F: a timer deadline passed */
static volatile int resend_flag;        /* signal arrived where F could not act: H resends */
static volatile uint64_t pub_deadline = UINT64_MAX;   /* earliest htimer deadline (host_now_ns time base) */
static int h_wake_fd = -1;              /* eventfd: F -> H (deadline changed / kick consumed) */
static cpu_regs_t async_saved;
static volatile int async_valid;
static clockid_t f_cpu_clock;
static volatile uint64_t vt_skip;       /* --vtime: idle time skipped */
static bool h_started;
/* M2-T2: deadlines via a POSIX timer that signals thread F directly (SIGRTMIN, si_code SI_TIMER) instead of
 * thread H's timerfd + tgkill: one wake-up per deadline, H only resends deferred kicks.  Off with --vtime, if
 * timer_create fails, EL71_HTIMER=1, or g_opts.ptimer == 0 (unit tests: they drive timers without F's safe
 * points, so the old path's behaviour is kept there). */
static bool ptimer_on;
static timer_t ptimer;
static uint64_t ptimer_armed = UINT64_MAX;
static uint64_t ptimer_sets;
static volatile int host_waiting;      /* F sleeps in vcpu_wait_event: it services kicks itself */

/* ---------------- time ---------------- */
static uint64_t mono_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + t.tv_nsec;
}

uint64_t vtime_now_ns(void)
{
    struct timespec t;
    if (!f_tid || clock_gettime(f_cpu_clock, &t)) return vt_skip;
    return (uint64_t)t.tv_sec * 1000000000ull + t.tv_nsec + vt_skip;
}

/* ---------------- guest memory helpers ---------------- */
static uint8_t rd8(uint32_t a) { return (uint8_t)(nu_rd(a & ~3u) >> ((a & 3) * 8)); }

bool irq_guest_code_pc(uint32_t pc)
{
    return (pc >= FLASH_BASE && pc < FLASH_BASE + FLASH_SIZE) || (pc >= SDRAM_BASE && pc < SDRAM_BASE + SDRAM_SIZE) ||
           (pc >= VMWIN_BASE && pc < VMWIN_BASE + VMWIN_SIZE) || (pc >= SRAM_BASE && pc < SRAM_BASE + SRAM_SIZE) ||
           exthp_owns(pc);                                     /* ELF code in the EL71_EXTHEAP_MB heap */
}

static void set_pc(cpu_regs_t *r, uint32_t pc)
{
    uint32_t a = pc & ~1u;
    if (a < ITCM_SIZE) {
        uint32_t t = itcm_exec_target(a);
        if (!t) LOGE("irq", "handler %08x in ITCM outside the flash copies", pc);
        a = t;
    }
    r->r[15] = a;
    if (pc & 1) r->cpsr |= CPSR_T;
    else r->cpsr &= ~CPSR_T;
}

static void irq_fatal(cpu_regs_t *r, const char *fmt, ...) PRINTF(2, 3);
static void irq_fatal(cpu_regs_t *r, const char *fmt, ...)
{
    char what[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    guest_fatal(r, what, false);
}

/* ---------------- timers / kicks (thread F) ---------------- */
static void wake_h(void)
{
    if (h_wake_fd >= 0) {
        uint64_t one = 1;
        ssize_t rc = write(h_wake_fd, &one, sizeof one);
        (void)rc;
    }
}

static void ptimer_arm(uint64_t d)
{
    if (d == ptimer_armed) return;
    ptimer_armed = d;
    struct itimerspec its;
    memset(&its, 0, sizeof its);
    if (d != UINT64_MAX) {
        if (!d) d = 1;
        its.it_value.tv_sec = (time_t)(d / 1000000000u);
        its.it_value.tv_nsec = (long)(d % 1000000000u);
    }
    timer_settime(ptimer, TIMER_ABSTIME, &its, NULL);
    ptimer_sets++;
}

void irq_timers_changed(void)
{
    uint64_t d = timers_next_deadline(), old = pub_deadline;
    pub_deadline = d;
    if (ptimer_on) { ptimer_arm(d); return; }
    if (d < old) wake_h();
}

void timers_on_change(void) { irq_timers_changed(); }   /* strong override of timers.c's weak hook */

/* run due host timers if thread H asked for it (cheap otherwise) */
static int in_host_timers;   /* F runs device timers itself and checks the VIC afterwards: no self-signal */

static int run_timers(void)
{
    in_host_timers++;
    int n = timers_run_due();
    in_host_timers--;
    return n;
}

static void service_kick(void)
{
    if (__atomic_exchange_n(&kick_flag, 0, __ATOMIC_SEQ_CST)) {
        resend_flag = 0;
        run_timers();
        irq_timers_changed();
        if (!ptimer_on) wake_h();
    }
}

static void signal_f(void)
{
    if (f_tid) syscall(SYS_tgkill, getpid(), f_tid, SIGRTMIN);
}

/* strong override of timers.c's weak timers_wake_f (htimer_post from any thread): F runs the posted callbacks at
 * its next safe point; a sleeping F wakes now (SIGRTMIN ends its wait), a busy one is re-signalled by H */
void timers_wake_f(void)
{
    __atomic_store_n(&kick_flag, 1, __ATOMIC_SEQ_CST);
    if (!f_tid || (pid_t)syscall(SYS_gettid) == f_tid) return;    /* F itself: taken at the next safe point */
    signal_f();
    wake_h();
}

/* strong override of irq.h's weak irq_kick: a line became pending (called by the VIC on thread F) */
void irq_kick(void)
{
    if (vcpu.cpsr & PSR_I) return;        /* taken at the next safe point that clears I */
    if (in_host_timers) return;           /* the caller looks at the VIC right after */
    signal_f();                           /* in a trap handler: pended until it returns, then async path */
}

/* ---------------- tick gate (vic.h) ---------------- */
static bool tick_gate = true;
static int tick_line = -1;
static uint64_t gate_releases;

static void tick_gate_check(void)
{
    if (tick_line < 0 || !vic_held((unsigned)tick_line)) return;
    if (nu_rd(NU_EXECUTE_HISR) || nu_rd(NU_INT_COUNT)) return;     /* HISRs of the last tick still pending */
    gate_releases++;
    vic_hold((unsigned)tick_line, false);
}

/* ---------------- IRQ entry / exit ---------------- */
static void call_handler(cpu_regs_t *r, uint32_t h, int n, unsigned ret_slot)
{
    r->r[0] = (uint32_t)n;
    r->r[14] = HLE_SLOT_ADDR(ret_slot);
    if (!h) h = IRQ_EMPTY_HDL;
    set_pc(r, h);
}

/* Context_Save part shared by type 2 and 3 */
static void enter_nucleus(cpu_regs_t *r, irec_t *rec)
{
    uint32_t cnt = nu_rd(NU_INT_COUNT);
    bool sched_ctx = r->r[15] == HLE_SLOT_ADDR(NU_SLOT_SCHED);
    bool robust = cnt == 0 && !nu_rd(NU_CURRENT_THREAD) && !sched_ctx;
    if (cnt > 0 || robust) {
        rec->saved = true;
        rec->regs = *r;
        rec->vcpsr = vcpu.cpsr;
        if (robust) {
            irq_stats.robust_saves++;
            if (log_once(0x4952510000000000ull | r->r[15]))
                LOGW("irq", "IRQ %d with no current thread outside the scheduler (pc=%08x, boot code?): context kept by the host",
                     rec->n, r->r[15]);
        }
    }
    nu_irq_enter(r);
    if (robust) r->r[13] = (rec->regs.r[13] - 64) & ~7u;   /* do not run over the interrupted stack */
}

static void exit_nucleus(cpu_regs_t *r)
{
    irec_t *rec = &recs[--nrec];
    vcpu_set_control_nobank(MODE_SYS | PSR_IF);
    if (rec->saved) {
        uint32_t cnt = nu_rd(NU_INT_COUNT);
        if (!cnt) { irq_fatal(r, "IRQ exit: TCD_Interrupt_Count already 0"); return; }
        nu_wr(NU_INT_COUNT, cnt - 1);
        *r = rec->regs;
        vcpu.cpsr = rec->vcpsr;
        vcpu_safe_point(r);
        return;
    }
    if (!nu_irq_exit(r)) irq_fatal(r, "IRQ exit: TCD_Interrupt_Count did not reach 0 (nesting mismatch)");
}

/* C version of TMT_Timer_Interrupt 0x6C8..0x758 (before Context_Save) */
static void c_tick(void)
{
    nu_wr(TMD_SYSTEM_CLOCK, nu_rd(TMD_SYSTEM_CLOCK) + 1);
    if (nu_rd(TMD_TIMER_STATE) == 0) {
        uint32_t t = nu_rd(TMD_TIMER);
        if (t == 0 || (nu_wr(TMD_TIMER, t - 1), t - 1 == 0)) nu_wr(TMD_TIMER_STATE, 2);
    }
    if (nu_rd(TMD_TIME_SLICE_STATE) == 0) {
        uint32_t s = nu_rd(TMD_TIME_SLICE);
        if (s == 0 || (nu_wr(TMD_TIME_SLICE, s - 1), s - 1 == 0)) {
            nu_wr(TMD_TIME_SLICE_STATE, 2);
            uint32_t cur = nu_rd(NU_CURRENT_THREAD);
            nu_wr(TMD_TIME_SLICE_TASK, cur);
            if (cur) nu_wr(cur + TC_CUR_SLICE, 1);
        }
    }
    irq_stats.ticks++;
}

static void tick_hook_prologue(cpu_regs_t *r);

bool irq_take(cpu_regs_t *r, bool async)
{
    if (vcpu.cpsr & PSR_I) {
        if (async) {                                  /* journal (DESIGN R1): must never happen */
            irq_stats.async_with_i++;
            LOGE("irq", "async IRQ entry attempted with vcpsr.I=1 at pc=%08x", r->r[15]);
        }
        return false;
    }
    int n = vic_take();
    if (n >= 0) { extern void tpu_irq_entry(int n); tpu_irq_entry(n); }
    if (n < 0) return false;
    if (nrec == (int)ARRAY_SIZE(recs)) { irq_fatal(r, "IRQ nesting deeper than %d", nrec); return false; }
    unsigned type = rd8(IRQ_TYPE_TAB + n);
    uint32_t h = nu_rd(IRQ_HDL_TAB + 4 * n);
    irec_t *rec = &recs[nrec++];
    memset(rec, 0, sizeof *rec);
    rec->n = n;
    rec->type = type;
    irq_stats.taken++;
    if (async) irq_stats.taken_async++;
    else irq_stats.taken_sync++;
    LOGT("irq", "take %d type %u handler %08x %s pc=%08x %s", n, type, h, async ? "async" : "sync", r->r[15],
         vcpu_mode_name(vcpu.cpsr));
    switch (type) {
    case 1:
        rec->saved = true;
        rec->regs = *r;
        rec->vcpsr = vcpu.cpsr;
        rec->irq_sp = vcpu.bank_sp[2];
        r->r[13] = ((rec->irq_sp ? rec->irq_sp : r->r[13] - 0x100) - 32) & ~7u;
        vcpu_set_control_nobank(MODE_IRQ | PSR_I | (vcpu.cpsr & PSR_F));
        call_handler(r, h, n, SLOT_RET_T1);
        return true;
    case 2:
        enter_nucleus(r, rec);
        call_handler(r, h, n, SLOT_RET_T2);
        return true;
    case 3:
        if (tick_gate) { vic_hold((unsigned)n, true); tick_line = n; }
        vic_ack();
        rec->acked = true;
        c_tick();
        enter_nucleus(r, rec);
        r->r[0] = 0;
        r->r[14] = HLE_SLOT_ADDR(SLOT_RET_TICK);
        set_pc(r, ITCM_TICK_HOOK);
        tick_hook_prologue(r);
        return true;
    default:
        nrec--;
        irq_fatal(r, "IRQ %d has type %u (0 = FIQ-only / unregistered line, handler %08x)", n, type, h);
        return false;
    }
}

/* M2-T2: the tick hook (ITCM 0x67C = flash A12DDC34) starts with `push {r4,lr}; r4 = 0x81AEC; [r4+12]++;
 * TPU SRC0 |= CLRR` (two MMIO traps per frame), then calls *(0x81AF0) and tail-calls *(0x81AF4).  Do the
 * prologue here and enter the hook after it (A12DDC58), if the flash copy is the expected code. */
#define TICK_HOOK_FLASH 0xA12DDC34u
#define TICK_HOOK_BODY  0xA12DDC58u
static void tick_hook_prologue(cpu_regs_t *r)
{
    static const uint32_t expect[] = { 0xE92D4010, 0xE59F4038, 0xE59F1038, 0xE594000C, 0xE2800001, 0xE584000C,
                                       0xE59100F8, 0xE3800C40, 0xE58100F8 };
    static int ok = -1;
    if (ok < 0) {
        ok = r->r[15] == TICK_HOOK_FLASH && !memcmp((const void *)(uintptr_t)TICK_HOOK_FLASH, expect, sizeof expect) &&
             nu_rd(TICK_HOOK_FLASH + 0x44) == 0x00081AECu && nu_rd(TICK_HOOK_FLASH + 0x48) == PMB8876_TPU_BASE;
        LOGD("irq", "tick hook prologue in the host: %s", ok ? "yes" : "no (unexpected code, run it as is)");
    }
    if (!ok || r->r[15] != TICK_HOOK_FLASH) return;
    uint32_t sp = r->r[13] - 8, r4 = 0x00081AECu;
    nu_wr(sp, r->r[4]);
    nu_wr(sp + 4, r->r[14]);
    r->r[13] = sp;
    r->r[4] = r4;
    nu_wr(r4 + 12, nu_rd(r4 + 12) + 1);
    tpu_src_or(0, 0x4000);          /* TPU_SRC0 |= CLRR, as the guest would (raises a queued frame) */
    r->r[0] = nu_rd(r4 + 12);       /* r0/r1 as left by the original prologue */
    r->r[1] = PMB8876_TPU_BASE;
    r->r[15] = TICK_HOOK_BODY;
}

static void hle_ret_t1(cpu_regs_t *r)
{
    if (!nrec || recs[nrec - 1].type != 1) { irq_fatal(r, "type-1 IRQ return without a matching entry"); return; }
    irec_t *rec = &recs[--nrec];
    vic_ack();
    *r = rec->regs;
    vcpu.cpsr = rec->vcpsr;
    vcpu.bank_sp[2] = rec->irq_sp;
    vcpu_safe_point(r);
}

static void hle_ret_t2(cpu_regs_t *r)
{
    if (!nrec || recs[nrec - 1].type != 2) { irq_fatal(r, "type-2 IRQ return without a matching entry"); return; }
    vic_ack();
    exit_nucleus(r);
}

static void hle_ret_tick(cpu_regs_t *r)
{
    if (!nrec || recs[nrec - 1].type != 3) { irq_fatal(r, "tick hook return without a matching entry"); return; }
    if (nu_rd(TMD_TIMER_STATE) == 2 || nu_rd(TMD_TIME_SLICE_STATE) == 2) {
        nu_activate_hisr(TMD_HISR);
        irq_stats.hisr_activations++;
    }
    exit_nucleus(r);
}

/* slot 504: the SIGRTMIN handler redirected the guest here */
static void hle_async(cpu_regs_t *r)
{
    if (!async_valid) { irq_fatal(r, "async IRQ slot entered without a saved context"); return; }
    *r = async_saved;
    async_valid = 0;
    service_kick();
    if (vcpu.cpsr & PSR_I) return;                 /* timers only; IRQs wait for a safe point */
    tick_gate_check();
    if (g_opts.sync_irq_only) return;
    if (vic_pending() < 0) return;
    irq_take(r, true);
}

/* ---------------- NU_Sleep probe (hle.tsv slot 260, acceptance "NU_Sleep returns") ----------------
 * A009CD50: if (ticks && cur && cur->id == 'TASK') b TCC_Task_Sleep A009C484 (ARM), else bx lr.  The probe does
 * the same, but returns through slot 503 to log the sleep length in TMD_System_Clock ticks. */
#define SLOT_SLEEP_RET 503
#define NU_TCC_TASK_SLEEP 0xA009C484u
static struct { uint32_t tcb, lr, ticks, clk; } sleeps[64];
static uint64_t sleep_calls, sleep_returns;

static void hle_sleep_probe(cpu_regs_t *r)
{
    uint32_t cur = nu_rd(NU_CURRENT_THREAD);
    if (!r->r[0] || !cur || nu_rd(cur + TC_ID) != NU_ID_TASK) return;      /* pc = lr already */
    sleep_calls++;
    for (unsigned i = 0; i < ARRAY_SIZE(sleeps); i++)
        if (!sleeps[i].tcb || sleeps[i].tcb == cur) {
            sleeps[i].tcb = cur;
            sleeps[i].lr = r->r[14];
            sleeps[i].ticks = r->r[0];
            sleeps[i].clk = nu_rd(TMD_SYSTEM_CLOCK);
            r->r[14] = HLE_SLOT_ADDR(SLOT_SLEEP_RET);
            break;
        }
    set_pc(r, NU_TCC_TASK_SLEEP);
}

/* power diagnostics (dev/pm.c): caller and length of the NU_Sleep a task is in (0 if none recorded) */
uint32_t irq_sleep_caller(uint32_t tcb, uint32_t *ticks)
{
    for (unsigned i = 0; i < ARRAY_SIZE(sleeps); i++)
        if (sleeps[i].tcb == tcb) { if (ticks) *ticks = sleeps[i].ticks; return sleeps[i].lr; }
    return 0;
}

static void hle_sleep_ret(cpu_regs_t *r)
{
    uint32_t cur = nu_rd(NU_CURRENT_THREAD);
    for (unsigned i = 0; i < ARRAY_SIZE(sleeps); i++)
        if (sleeps[i].tcb == cur) {
            char nm[12];
            sleep_returns++;
            uint32_t el = nu_rd(TMD_SYSTEM_CLOCK) - sleeps[i].clk;
            if (sleep_returns <= 5 || log_level >= LOG_DBG)
                LOGI("irq", "NU_Sleep(%u) returned in task %s after %u ticks (#%llu)", sleeps[i].ticks,
                     nu_thread_name(cur, nm), el, (unsigned long long)sleep_returns);
            set_pc(r, sleeps[i].lr);
            sleeps[i].tcb = 0;
            return;
        }
    irq_fatal(r, "NU_Sleep probe: return in thread %08x without a recorded call", cur);
}
HLE_STUB("nu_sleep_probe", hle_sleep_probe, 0);

/* ---------------- vcpu.c hooks (strong versions) ---------------- */
bool vcpu_irq_poll(cpu_regs_t *r)
{
    service_kick();
    tick_gate_check();
    if (vic_pending() < 0) return false;
    return irq_take(r, false);
}

bool vcpu_irq_pending(void)
{
    service_kick();
    tick_gate_check();
    return vic_pending() >= 0;
}

void vcpu_wait_event(uint64_t max_ns)
{
    service_kick();
    tick_gate_check();
    run_timers();
    if (vic_pending() >= 0) { irq_timers_changed(); return; }
    uint64_t now = host_now_ns(), target = now + max_ns, dl = timers_next_deadline();
    if (dl < target) target = dl;
    if (g_opts.vtime) {
        if (target > now) vt_skip += target - now;
        run_timers();
        irq_timers_changed();
        return;
    }
    /* ptimer mode: deadlines arrive as SIGRTMIN (SI_TIMER).  SIGRTMIN stays blocked while F waits and is taken
     * with sigtimedwait, so a deadline that passes before the wait starts is not lost (it stays pending). */
    sigset_t blk, old_mask;
    if (ptimer_on) {
        target = now + max_ns;
        ptimer_arm(dl);
        sigemptyset(&blk);
        sigaddset(&blk, SIGRTMIN);
        pthread_sigmask(SIG_BLOCK, &blk, &old_mask);
    }
    host_waiting = 1;
    while (now < target) {
        uint64_t w = target - now;
        struct timespec ts = { (time_t)(w / 1000000000u), (long)(w % 1000000000u) };
        if (ptimer_on) {
            /* take SIGRTMIN synchronously (no handler frame); other signals (exit, SIGPROF) interrupt it */
            siginfo_t si;
            if (!kick_flag && sigtimedwait(&blk, &si, &ts) == SIGRTMIN) {
                irq_stats.sig_total++;
                irq_stats.sig_waited++;
                if (si.si_code == SI_TIMER) {
                    if (!kick_flag) irq_stats.kicks++;
                    kick_flag = 1;
                    ptimer_armed = UINT64_MAX;
                }
            }
        } else ppoll(NULL, 0, &ts, NULL);    /* SIGRTMIN (H kick, device) interrupts it */
        service_kick();
        run_timers();
        if (vic_pending() >= 0) break;
        now = host_now_ns();
        dl = timers_next_deadline();
        if (ptimer_on) ptimer_arm(dl);
        else if (dl < target) target = dl;
    }
    host_waiting = 0;
    if (ptimer_on) pthread_sigmask(SIG_SETMASK, &old_mask, NULL);
    run_timers();
    irq_timers_changed();
}

/* ---------------- SIGRTMIN ---------------- */
static void on_rtmin(int sig, siginfo_t *si, void *ctx)
{
    (void)sig;
    (void)si;
    cpu_regs_t *r = (cpu_regs_t *)&((ucontext_t *)ctx)->uc_mcontext.arm_r0;
    uint32_t pc = r->r[15];
    irq_stats.sig_total++;
    if (si && si->si_code == SI_TIMER) {             /* ptimer mode: a deadline passed */
        if (!kick_flag) irq_stats.kicks++;
        kick_flag = 1;
        ptimer_armed = UINT64_MAX;                  /* one-shot: re-arm at the next change */
    }
    /* r13 < 0x2008: reset code right after a mode switch, banked sp not loaded yet (0); the slot-504 entry pushes
     * 8 bytes on the guest stack and would fault on the unmapped ITCM page (seen on the phone when a timer
     * deadline passed during a slow start-up, M2-T4) -> defer like any other unsafe point */
    if (host_pc(pc) || hle_depth || async_valid || !irq_guest_code_pc(pc) || r->r[13] < 0x2008u) {
        irq_stats.sig_deferred++;
        resend_flag = 1;
        if (ptimer_on && si && si->si_code == SI_TIMER && h_wake_fd >= 0 && !host_waiting) {   /* H resends */
            uint64_t one = 1;
            ssize_t rc = write(h_wake_fd, &one, sizeof one);
            (void)rc;
        }
        return;
    }
    bool masked = vcpu.cpsr & PSR_I;
    bool want_irq = !masked && !g_opts.sync_irq_only && vic_pending() >= 0;
    if (masked && vic_pending() >= 0) irq_stats.sig_masked++;
    if (!want_irq && !kick_flag) return;
    async_saved = *r;
    async_valid = 1;
    r->r[15] = HLE_SLOT_ADDR(SLOT_ASYNC);
    r->cpsr &= ~(CPSR_T | 0x0600FC00u);          /* ARM state, IT bits clear */
}

/* ---------------- thread H ---------------- */
static uint64_t h_now(void) { return g_opts.vtime ? vtime_now_ns() : mono_ns(); }

static void *thread_h(void *arg)
{
    (void)arg;
    sigset_t all;
    sigfillset(&all);
    pthread_sigmask(SIG_BLOCK, &all, NULL);
    int ep = epoll_create1(EPOLL_CLOEXEC);
    int tfd = timerfd_create(CLOCK_MONOTONIC, TFD_CLOEXEC | TFD_NONBLOCK);
    struct epoll_event ev = { .events = EPOLLIN, .data.fd = tfd };
    epoll_ctl(ep, EPOLL_CTL_ADD, tfd, &ev);
    ev.data.fd = h_wake_fd;
    epoll_ctl(ep, EPOLL_CTL_ADD, h_wake_fd, &ev);
    for (;;) {
        uint64_t dl = pub_deadline, now = h_now();
        int timeout = -1;
        bool waiting_f = kick_flag || resend_flag;
        if (waiting_f || g_opts.vtime) timeout = 1;
        struct itimerspec its;
        memset(&its, 0, sizeof its);
        if (!waiting_f && !g_opts.vtime && dl != UINT64_MAX && !ptimer_on) {
            if (dl <= now) dl = now + 1000;
            its.it_value.tv_sec = (time_t)(dl / 1000000000u);
            its.it_value.tv_nsec = (long)(dl % 1000000000u);
        }
        timerfd_settime(tfd, TFD_TIMER_ABSTIME, &its, NULL);
        struct epoll_event evs[4];
        int k = epoll_wait(ep, evs, 4, timeout);
        for (int i = 0; i < k; i++) {
            uint64_t v;
            ssize_t rc = read(evs[i].data.fd, &v, sizeof v);
            (void)rc;
            if (evs[i].data.fd == h_wake_fd) __atomic_add_fetch(&irq_stats.wakeups, 1, __ATOMIC_RELAXED);
        }
        now = h_now();
        dl = pub_deadline;
        if (dl <= now && !ptimer_on) {
            if (!kick_flag) __atomic_add_fetch(&irq_stats.kicks, 1, __ATOMIC_RELAXED);
            else __atomic_add_fetch(&irq_stats.resends, 1, __ATOMIC_RELAXED);
            kick_flag = 1;
            signal_f();
        } else if (resend_flag && (vic_pending() >= 0 || kick_flag)) {
            resend_flag = 0;
            __atomic_add_fetch(&irq_stats.resends, 1, __ATOMIC_RELAXED);
            signal_f();
        } else if (resend_flag) resend_flag = 0;
    }
    return NULL;
}

/* ---------------- tick rate monitor ---------------- */
static htimer_t *mon_timer;
static uint64_t mon_t0, mon_c0;
static bool mon_started;
static uint64_t mon_last_ns, mon_last_traps, mon_last_cpu_us, mon_last_sys_us, mon_last_f_us, mon_last_wfi, mon_last_sig;
extern uint64_t vcpu_wfi_count;

/* traps (all kinds except HLE slot calls) and process CPU time (all threads) for the per-interval rates (M2-T2) */
static uint64_t mon_traps(void)
{
    uint64_t t = 0;
    for (int k = 0; k < TK_NKINDS; k++) if (k != TK_HLE) t += trap_total(k);
    return t;
}
static uint64_t mon_cpu_us(uint64_t *sys_us)
{
    struct rusage ru;
    if (getrusage(RUSAGE_SELF, &ru)) return 0;
    *sys_us = (uint64_t)ru.ru_stime.tv_sec * 1000000u + ru.ru_stime.tv_usec;
    return (uint64_t)(ru.ru_utime.tv_sec + ru.ru_stime.tv_sec) * 1000000u + ru.ru_utime.tv_usec + ru.ru_stime.tv_usec;
}
static uint64_t mon_thread_us(void)   /* thread F (mon_cb runs on it) */
{
    struct timespec ts;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts)) return 0;
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static void mon_cb(void *o)
{
    (void)o;
    uint32_t clk = nu_rd(TMD_SYSTEM_CLOCK);
    uint64_t now = host_now_ns();
    if (!mon_started) {
        if (clk) { mon_started = true; mon_t0 = now; mon_c0 = clk; }
        return;
    }
    double dt = (now - mon_t0) / 1e9;
    uint64_t sys = 0, traps = mon_traps(), cpu = mon_cpu_us(&sys), fus = mon_thread_us();
    uint64_t wfi = vcpu_wfi_count, sig = irq_stats.sig_total;
    double di = mon_last_ns ? (now - mon_last_ns) / 1e9 : 0, pc = di > 0 ? 1 / (di * 1e4) : 0, ps = di > 0 ? 1 / di : 0;
    char gbs[160];
    gbs_pool_line(gbs, sizeof gbs);
    static int census = -1;
    if (census < 0) { const char *e = getenv("EL71_GBS_CENSUS"); census = e ? atoi(e) > 0 ? atoi(e) : 1 : 0; }
    LOGI("irq", "TMD_System_Clock=%u: %.1f ticks/s over %.1f s (expected 216.7)%s; IRQs %llu (async %llu), HISR(tick) %llu; "
         "traps %.0f/s, cpu %.1f%% (sys %.1f%%, thread F %.1f%%), wfi %.0f/s, SIGRTMIN %.0f/s%s",
         clk, dt > 0 ? (clk - mon_c0) / dt : 0.0, dt, g_opts.vtime ? " [vtime]" : "",
         (unsigned long long)irq_stats.taken, (unsigned long long)irq_stats.taken_async,
         (unsigned long long)irq_stats.hisr_activations, (traps - mon_last_traps) * ps, (cpu - mon_last_cpu_us) * pc,
         (sys - mon_last_sys_us) * pc, (fus - mon_last_f_us) * pc, (wfi - mon_last_wfi) * ps, (sig - mon_last_sig) * ps, gbs);
    if (census && gbs_pool_in_use() >= (unsigned)census) gbs_pool_census(LOG_INFO);   /* EL71_GBS_CENSUS=N blocks */
    static int tstats = -1;
    if (tstats < 0) { const char *e = getenv("EL71_TIMER_STATS"); tstats = e && *e == '1'; }
    if (tstats && di > 0) {   /* power: which host timers wake F (EL71_TIMER_STATS=1) */
        char tl[400];
        timers_census(tl, sizeof tl, di);
        LOGI("irq", "timers: %s", tl);
    }
    mon_last_ns = now; mon_last_traps = traps; mon_last_cpu_us = cpu; mon_last_sys_us = sys; mon_last_f_us = fus;
    mon_last_wfi = wfi; mon_last_sig = sig;
}

static void irq_exit_stats(void)
{
    if (mon_started) mon_cb(NULL);
    if (sleep_calls) LOGI("irq", "NU_Sleep calls %llu, returns %llu", (unsigned long long)sleep_calls,
                          (unsigned long long)sleep_returns);
    LOGI("irq", "entries %llu (async %llu, safe point %llu), ticks %llu, tick HISR %llu, kept-context %llu; SIGRTMIN %llu "
         "(deferred %llu, pending while I=1 %llu); thread H kicks %llu, resends %llu; async entries with vcpsr.I=1: %llu",
         (unsigned long long)irq_stats.taken, (unsigned long long)irq_stats.taken_async,
         (unsigned long long)irq_stats.taken_sync, (unsigned long long)irq_stats.ticks,
         (unsigned long long)irq_stats.hisr_activations, (unsigned long long)irq_stats.robust_saves,
         (unsigned long long)irq_stats.sig_total, (unsigned long long)irq_stats.sig_deferred,
         (unsigned long long)irq_stats.sig_masked, (unsigned long long)irq_stats.kicks,
         (unsigned long long)irq_stats.resends, (unsigned long long)irq_stats.async_with_i);
    LOGI("irq", "tick gate %s: %llu releases; deadlines via %s (%llu timer_settime)", tick_gate ? "on" : "off",
         (unsigned long long)gate_releases, ptimer_on ? "POSIX timer -> F" : "thread H", (unsigned long long)ptimer_sets);
}

static void keepalive_cb(void *o) { (void)o; }

/* ---------------- init ---------------- */
static int irqd_init(void)
{
    f_tid = (pid_t)syscall(SYS_gettid);
    const char *tg = getenv("EL71_TICK_GATE");
    if (tg && !strcmp(tg, "0")) tick_gate = false;
    if (pthread_getcpuclockid(pthread_self(), &f_cpu_clock)) f_cpu_clock = CLOCK_THREAD_CPUTIME_ID;
    hle_bind_fn(SLOT_ASYNC, (void *)hle_async, 0, "<irq async entry>");
    hle_bind_fn(SLOT_RET_T2, (void *)hle_ret_t2, 0, "<irq type-2 return>");
    hle_bind_fn(SLOT_RET_T1, (void *)hle_ret_t1, 0, "<irq type-1 return>");
    hle_bind_fn(SLOT_RET_TICK, (void *)hle_ret_tick, 0, "<irq tick-hook return>");
    hle_bind_fn(SLOT_SLEEP_RET, (void *)hle_sleep_ret, 0, "<NU_Sleep probe return>");
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = on_rtmin;
    sa.sa_flags = SA_SIGINFO | SA_ONSTACK | SA_RESTART;
    sigemptyset(&sa.sa_mask);
    if (sigaction(SIGRTMIN, &sa, NULL)) die("irq: sigaction SIGRTMIN");
    h_wake_fd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    if (h_wake_fd < 0) die("irq: eventfd");
    const char *ht = getenv("EL71_HTIMER");
    if (g_opts.ptimer && !g_opts.vtime && !(ht && !strcmp(ht, "1"))) {
        struct sigevent sev;
        memset(&sev, 0, sizeof sev);
        sev.sigev_notify = SIGEV_THREAD_ID;
        sev.sigev_signo = SIGRTMIN;
        sev._sigev_un._tid = f_tid;
        ptimer_on = timer_create(CLOCK_MONOTONIC, &sev, &ptimer) == 0;
        if (!ptimer_on) LOGW("irq", "timer_create(SIGEV_THREAD_ID): %s; deadlines via thread H", strerror(errno));
    }
    pthread_t th;
    pthread_attr_t at;
    pthread_attr_init(&at);
    pthread_attr_setstacksize(&at, 64 * 1024);
    if (pthread_create(&th, &at, thread_h, NULL)) die("irq: cannot start thread H");
    pthread_attr_destroy(&at);
    h_started = true;
    {   /* diagnostics (power): EL71_KEEPALIVE_US=N wakes thread F every N us with an empty timer */
        const char *ka = getenv("EL71_KEEPALIVE_US");
        if (ka && atoi(ka) > 0) htimer_periodic(htimer_new("keepalive", keepalive_cb, NULL), (uint64_t)atoi(ka) * 1000u);
    }
    mon_timer = htimer_new("irq-monitor", mon_cb, NULL);
    htimer_periodic(mon_timer, 5000000000ull);
    at_exit_hook(irq_exit_stats);
    LOGD("irq", "delivery: %s%s, thread H started", g_opts.sync_irq_only ? "safe points only" : "async + safe points",
         g_opts.vtime ? ", virtual time" : "");
    return 0;
}
EL71_DEVICE(irqdeliver, .init = irqd_init, .prio = 2);
