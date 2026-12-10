/* nucleus.c — Nucleus PLUS TCT/TMT assembler layer re-implemented on the host (nucleus.h, DESIGN §4.2,
 * D §1.2 + the disassembly A00A2900..A00A3400 in scratch/D/tct.s).  M1-T4.
 *
 * Every stub is a generic HLE stub (hle.h): it runs on the host stack with the guest registers in *r and switches
 * threads by rewriting r.  Nothing here calls back into guest code, so guest thread switches never nest host
 * frames; HISR entries are entered by rewriting r too (lr = HLE slot NU_SLOT_HISR_RET).
 *
 * Semantics follow the firmware code line by line (addresses in comments); deviations:
 *  - the svc-0 counters (TCB+0xAC / HCB+0x5C) are kept at 0 while a HISR runs (svc 0 is a NOP in the image);
 *  - TCT_Control_To_System does not write *(0) when the thread holds no protection;
 *  - no spin: an empty ready list waits in vcpu_wait_event() (DESIGN §4.5). */
#define _GNU_SOURCE
#include <stdio.h>
#include <string.h>
#include "nucleus.h"
#include "vcpu.h"
#include "hle.h"
#include "trap.h"
#include "mem.h"
#include "log.h"
#include "dev.h"

uint32_t nu_hisr_shell_pc = NU_ADDR_HISR_SHELL;
nu_stats_t nu_stats;
static bool sched_started;

/* ---------------- guest memory ---------------- */
/* low addresses (system stack 0x27FC, SYSTEM HISR stack 0x2000) may live in the DTCM shadow (qemu-arm) */
static __attribute__((noinline)) uint32_t shadow_rd(uint32_t a, unsigned n)
{
    uint32_t v = 0;
    if (a + n <= sizeof itcm_shadow) memcpy(&v, itcm_shadow + a, n);
    return v;
}
static __attribute__((noinline)) void shadow_wr(uint32_t a, uint32_t v)
{
    if (a + 4 <= sizeof itcm_shadow) memcpy(itcm_shadow + a, &v, 4);
}
uint32_t nu_rd(uint32_t a)
{
    if (a < lowshadow_limit) return shadow_rd(a, 4);
    return *(volatile uint32_t *)(uintptr_t)a;
}
void nu_wr(uint32_t a, uint32_t v)
{
    if (a < lowshadow_limit) { shadow_wr(a, v); return; }
    *(volatile uint32_t *)(uintptr_t)a = v;
}
static uint8_t nu_rd8(uint32_t a)
{
    if (a < lowshadow_limit) return (uint8_t)shadow_rd(a, 1);
    return *(volatile uint8_t *)(uintptr_t)a;
}
#define CUR() nu_rd(NU_CURRENT_THREAD)

const char *nu_thread_name(uint32_t tcb, char *buf)
{
    if (!tcb) { strcpy(buf, "-"); return buf; }
    for (int i = 0; i < 8; i++) {
        uint8_t c = nu_rd8(tcb + TC_NAME + i);
        if (!c) { buf[i] = 0; return buf; }
        buf[i] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
    }
    buf[8] = 0;
    return buf;
}

static bool is_task(uint32_t tcb) { return nu_rd(tcb + TC_ID) == NU_ID_TASK; }

static void set_pc(cpu_regs_t *r, uint32_t pc)
{
    r->r[15] = pc & ~1u;
    if (pc & 1) r->cpsr |= CPSR_T;
    else r->cpsr &= ~CPSR_T;
}

static void nu_fatal(cpu_regs_t *r, const char *fmt, ...) PRINTF(2, 3);
static void nu_fatal(cpu_regs_t *r, const char *fmt, ...)
{
    char what[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    guest_fatal(r, what, false);
}

/* ---------------- VFP state per thread ----------------
 * The firmware never uses VFP, but elfs built for the Nokia (-mfpu=vfp) do, and any IRQ or thread switch runs host
 * C code (hard-float) and other threads in between. hle_asm.S keeps the guest's d0-d15/FPSCR in hle_guest_vfp
 * while a stub runs; here every place that suspends a thread stores that copy for it and dispatch() loads the copy
 * of the thread it resumes (threads that never saved one get the current copy, as before). */
#define NU_VFP_SLOTS 96
static struct { uint32_t tcb; uint32_t v[HLE_VFP_WORDS]; } vfp_slot[NU_VFP_SLOTS];
static int vfp_used;

void nu_vfp_suspend(uint32_t t)
{
    int i;
    for (i = 0; i < vfp_used && vfp_slot[i].tcb != t; i++)
        ;
    if (i == vfp_used) {
        if (vfp_used == NU_VFP_SLOTS) return;
        vfp_used++;
        vfp_slot[i].tcb = t;
    }
    memcpy(vfp_slot[i].v, hle_guest_vfp, sizeof hle_guest_vfp);
}

void nu_vfp_resume(uint32_t t)
{
    for (int i = 0; i < vfp_used; i++)
        if (vfp_slot[i].tcb == t) {
            memcpy(hle_guest_vfp, vfp_slot[i].v, sizeof hle_guest_vfp);
            return;
        }
}

/* ---------------- frames ---------------- */
/* type 0: [0][cpsr][r4..r12][pc] below sp; returns the new sp */
static uint32_t save_frame0(const cpu_regs_t *r, uint32_t sp, uint32_t pc, uint32_t cpsr)
{
    sp -= 0x30;
    nu_wr(sp, 0);
    nu_wr(sp + 4, cpsr);
    for (int i = 0; i < 9; i++) nu_wr(sp + 8 + 4 * i, r->r[4 + i]);
    nu_wr(sp + 44, pc);
    return sp;
}

/* type 1: [1][cpsr][r0..r12][sp][lr][pc] below r->sp */
static uint32_t save_frame1(const cpu_regs_t *r, uint32_t cpsr)
{
    uint32_t sp = r->r[13] - 0x48;
    nu_wr(sp, 1);
    nu_wr(sp + 4, cpsr);
    for (int i = 0; i < 13; i++) nu_wr(sp + 8 + 4 * i, r->r[i]);
    nu_wr(sp + 60, r->r[13]);
    nu_wr(sp + 64, r->r[14]);
    nu_wr(sp + 68, r->r[15] | ((cpsr & CPSR_T) ? 1 : 0));
    return sp;
}

static void time_slice_save(uint32_t t, bool reset)   /* "if TMD_Time_Slice_State == 0" blocks of TCT */
{
    if (nu_rd(TMD_TIME_SLICE_STATE) == 0) {
        nu_wr(t + TC_CUR_SLICE, reset ? nu_rd(t + TC_TIME_SLICE) : nu_rd(TMD_TIME_SLICE));
        nu_wr(TMD_TIME_SLICE_STATE, 1);
    }
}

/* A00A3294: Siemens dispatch hook */
static void ctx_hook(uint32_t t)
{
    uint32_t v = nu_rd(t + (is_task(t) ? TC_TASK_CTX : TC_HISR_CTX));
    if (nu_rd(NU_THREAD_CTX) != v) nu_wr(NU_THREAD_CTX, v);
}

/* TCT_Schedule body A00A2BB8..A00A2C04 + A00A3338 / A00A33D0: make t current and restore its frame into r */
static void dispatch(cpu_regs_t *r, uint32_t t)
{
    char nm[12];
    vcpu.cpsr |= PSR_IF;
    nu_wr(NU_CURRENT_THREAD, t);
    nu_wr(t + TC_SCHEDULED, nu_rd(t + TC_SCHEDULED) + 1);
    uint32_t slice = nu_rd(t + TC_CUR_SLICE);
    if (slice) {
        nu_wr(TMD_TIME_SLICE, slice);
        nu_wr(TMD_TIME_SLICE_STATE, 0);
    }
    nu_vfp_resume(t);
    uint32_t sp = nu_rd(t + TC_STACK_PTR);
    uint32_t type = nu_rd(sp), cpsr = nu_rd(sp + 4), pc;
    if (type == 1) {
        for (int i = 0; i < 13; i++) r->r[i] = nu_rd(sp + 8 + 4 * i);
        r->r[13] = nu_rd(sp + 60);
        r->r[14] = nu_rd(sp + 64);
        pc = nu_rd(sp + 68);
        nu_stats.dispatch_t1++;
    } else if (type == 0) {
        for (int i = 0; i < 4; i++) r->r[i] = 0;
        for (int i = 0; i < 9; i++) r->r[4 + i] = nu_rd(sp + 8 + 4 * i);
        pc = nu_rd(sp + 44);
        r->r[13] = sp + 0x30;
        nu_stats.dispatch_t0++;
    } else {
        nu_fatal(r, "dispatch %s tcb=%08x: bad frame type %08x at sp=%08x", nu_thread_name(t, nm), t, type, sp);
        return;
    }
    r->cpsr = cpsr & (0xF8000000u | CPSR_T);
    r->r[15] = pc & ((cpsr & CPSR_T) ? ~1u : ~3u);
    vcpu_set_control_nobank(cpsr);
    ctx_hook(t);
    nu_stats.dispatch++;
    if (log_once(0x4E55000000000000ull | t)) {
        bool task = is_task(t);
        LOGI("nu", "first run of %s %-8s tcb=%08x prio=%u entry=%08x stack=%08x-%08x", task ? "task" : "HISR",
             nu_thread_name(t, nm), t, nu_rd8(t + TC_PRIORITY), nu_rd(t + (task ? TC_TASK_ENTRY : TC_HISR_ENTRY)),
             nu_rd(t + TC_STACK_START), nu_rd(t + TC_STACK_END));
    }
    LOGD("nu", "-> %-8s %08x frame%u pc=%08x sp=%08x %s%s", nu_thread_name(t, nm), t, type, r->r[15], r->r[13],
         vcpu_mode_name(vcpu.cpsr), (vcpu.cpsr & PSR_I) ? " I" : "");
    vcpu_safe_point(r);
}

/* system context: no current thread, sp = system stack (TCT_Schedule entry state) */
static void enter_system_context(cpu_regs_t *r)
{
    r->r[13] = nu_rd(NU_SYSTEM_STACK);
    r->r[10] = nu_rd(NU_SYS_SL);
    r->r[15] = HLE_SLOT_ADDR(NU_SLOT_SCHED);
    r->cpsr &= ~CPSR_T;
}

/* TCT_Schedule A00A2B74 */
void nu_schedule(cpu_regs_t *r)
{
    for (;;) {
        vcpu_set_control_nobank(MODE_SYS | (nu_rd(NU_INT_LEVEL) & PSR_IF));
        enter_system_context(r);
        if (vcpu_safe_point(r)) return;               /* IRQ taken in the scheduler loop */
        uint32_t t = nu_rd(NU_EXECUTE_HISR);
        if (!t) t = nu_rd(NU_EXECUTE_TASK);
        if (t) { dispatch(r, t); return; }
        nu_stats.idle_waits++;
        if ((vcpu.cpsr & PSR_I) && log_once(0x4E55100000000000ull))
            LOGW("nu", "scheduler: nothing ready and TCD_Interrupt_Level masks IRQs: waiting forever");
        if (log_once(0x4E55100000000001ull)) LOGI("nu", "scheduler: no ready thread, idle wait for IRQs");
        vcpu_run_idle_hooks();
        vcpu_wait_event(10000000ull);
    }
}

/* ---------------- context switches out of a thread ---------------- */
/* TCT_Control_To_System A00A2C08 (resume at pc with cpsr when the thread runs again) */
static void ctl_to_system(cpu_regs_t *r, uint32_t pc, uint32_t cpsr)
{
    uint32_t t = CUR();
    if (!t) { nu_fatal(r, "TCT_Control_To_System without a current thread (lr=%08x)", r->r[14]); return; }
    vcpu.cpsr |= PSR_IF;
    uint32_t sp = save_frame0(r, r->r[13], pc, cpsr);
    nu_wr(NU_CURRENT_THREAD, 0);
    time_slice_save(t, true);
    nu_vfp_suspend(t);
    nu_wr(t + TC_STACK_PTR, sp);
    uint32_t p = nu_rd(t + TC_PROTECT);
    nu_wr(t + TC_PROTECT, 0);
    if (p) nu_wr(p, 0);                               /* release the protection */
    nu_stats.ctl_to_sys++;
    nu_schedule(r);
}

/* TCT_Schedule_Protected A00A2EB8: save current thread, run the protection owner directly */
static void sched_protected(cpu_regs_t *r, uint32_t owner, uint32_t pc, uint32_t cpsr)
{
    uint32_t t = CUR();
    if (!t || !owner) { nu_fatal(r, "TCT_Schedule_Protected: cur=%08x owner=%08x", t, owner); return; }
    vcpu.cpsr |= PSR_IF;
    uint32_t sp = save_frame0(r, r->r[13], pc, cpsr);
    nu_wr(NU_CURRENT_THREAD, 0);
    time_slice_save(t, true);
    nu_vfp_suspend(t);
    nu_wr(t + TC_STACK_PTR, sp);
    nu_stats.protect_block++;
    vcpu_set_control_nobank(MODE_SYS | PSR_IF);
    enter_system_context(r);
    dispatch(r, owner);
}

static void ret_to(cpu_regs_t *r, uint32_t lr, uint32_t saved_if)
{
    vcpu_set_if(saved_if);
    set_pc(r, lr);
    vcpu_safe_point(r);
}

/* TCT_Protect A00A2D00 (kind 0, arg = protect) and TCT_Protect_Switch A00A2E70 (kind 1, arg = thread).
 * When the protection is busy the thread blocks with a type-0 frame whose pc is HLE slot NU_SLOT_RETRY and
 * {kind, arg, saved I/F, lr} pushed just above it (what the firmware keeps on its stack across the bl). */
static void protect_loop(cpu_regs_t *r, unsigned kind, uint32_t arg, uint32_t saved_if, uint32_t lr)
{
    uint32_t cur = CUR(), owner;
    vcpu.cpsr |= PSR_IF;
    if (kind == 0) {
        owner = nu_rd(arg);
        if (!owner) {
            nu_wr(arg, cur);
            nu_wr(arg + 4, 0);
            nu_wr(cur + TC_PROTECT, arg);
            ret_to(r, lr, saved_if);
            return;
        }
        nu_wr(arg + 4, 1);
    } else {
        uint32_t prot = nu_rd(arg + TC_PROTECT);
        if (!prot) { ret_to(r, lr, saved_if); return; }
        nu_wr(prot + 4, 1);
        owner = nu_rd(prot);
    }
    uint32_t sp = r->r[13] - 16;
    nu_wr(sp, kind);
    nu_wr(sp + 4, arg);
    nu_wr(sp + 8, saved_if);
    nu_wr(sp + 12, lr);
    r->r[13] = sp;
    LOGT("nu", "protect busy (kind %u arg %08x): run owner %08x", kind, arg, owner);
    sched_protected(r, owner, HLE_SLOT_ADDR(NU_SLOT_RETRY), (r->cpsr & 0xF8000000u) | (vcpu.cpsr & 0xDF));
}

static void hle_protect(cpu_regs_t *r)
{
    if (!CUR()) return;
    protect_loop(r, 0, r->r[0], vcpu.cpsr & PSR_IF, r->r[14]);
}
static void hle_protect_switch(cpu_regs_t *r) { protect_loop(r, 1, r->r[0], vcpu.cpsr & PSR_IF, r->r[14]); }
static void hle_protect_retry(cpu_regs_t *r)
{
    uint32_t sp = r->r[13];
    unsigned kind = nu_rd(sp);
    uint32_t arg = nu_rd(sp + 4), saved = nu_rd(sp + 8), lr = nu_rd(sp + 12);
    r->r[13] = sp + 16;
    protect_loop(r, kind, arg, saved, lr);
}

/* TCT_Unprotect A00A2D68 */
static void hle_unprotect(cpu_regs_t *r)
{
    uint32_t cur = CUR();
    if (!cur) return;
    uint32_t saved = vcpu.cpsr & PSR_IF;
    vcpu.cpsr |= PSR_IF;
    uint32_t p = nu_rd(cur + TC_PROTECT);
    if (p) {
        if (nu_rd(p + 4)) {                            /* a thread waits for it: give up the CPU */
            ctl_to_system(r, r->r[14], (r->cpsr & (0xF8000000u | CPSR_T)) | (vcpu.cpsr & PSR_MODE) | saved);
            return;
        }
        nu_wr(p, 0);
        nu_wr(cur + TC_PROTECT, 0);
    }
    vcpu_set_if(saved);
    vcpu_safe_point(r);
}

/* TCT_Unprotect_Specific A00A2DC8 (r0 = protect) */
static void hle_unprotect_specific(cpu_regs_t *r)
{
    uint32_t cur = CUR(), p = r->r[0];
    if (!cur) return;
    uint32_t saved = vcpu.cpsr & PSR_IF;
    vcpu.cpsr |= PSR_IF;
    nu_wr(p, 0);
    if (nu_rd(p + 4)) {
        uint32_t sp = save_frame0(r, r->r[13], r->r[14], (r->cpsr & (0xF8000000u | CPSR_T)) | (vcpu.cpsr & PSR_MODE) | saved);
        nu_wr(NU_CURRENT_THREAD, 0);
        time_slice_save(cur, true);
        nu_vfp_suspend(cur);
        nu_wr(cur + TC_STACK_PTR, sp);
        nu_stats.ctl_to_sys++;
        nu_schedule(r);
        return;
    }
    vcpu_set_if(saved);
    vcpu_safe_point(r);
}

static void hle_ctl_to_system(cpu_regs_t *r) { ctl_to_system(r, r->r[14], vcpu_cpsr_full(r)); }

static void hle_sched_protected(cpu_regs_t *r) { sched_protected(r, r->r[0], r->r[14], vcpu_cpsr_full(r)); }

/* TCT_Signal_Exit A00A2C80: drop the signal frame, back to the saved sp */
static void hle_signal_exit(cpu_regs_t *r)
{
    uint32_t t = CUR();
    if (!t) { nu_fatal(r, "TCT_Signal_Exit without a current thread"); return; }
    vcpu.cpsr |= PSR_IF;
    nu_wr(NU_CURRENT_THREAD, 0);
    time_slice_save(t, true);
    nu_vfp_suspend(t);
    nu_wr(t + TC_STACK_PTR, nu_rd(t + TC_SAVED_SP));
    uint32_t p = nu_rd(t + TC_PROTECT);
    nu_wr(t + TC_PROTECT, 0);
    if (p) nu_wr(p, 0);
    nu_schedule(r);
}

static void hle_schedule(cpu_regs_t *r)
{
    if (!sched_started) {
        sched_started = true;
        char nm[12];
        LOGI("nu", "scheduler started (from lr=%08x): %u tasks, %u HISRs, execute_task=%s", r->r[14],
             nu_rd(NU_TOTAL_TASKS), nu_rd(NU_TOTAL_HISRS), nu_thread_name(nu_rd(NU_EXECUTE_TASK), nm));
        nu_dump_threads(LOG_INFO);
    }
    nu_schedule(r);
}
/* A00A33AC: SYS + mask, sp = system stack, -> TCT_Schedule */
static void hle_start_scheduler(cpu_regs_t *r)
{
    vcpu_set_control_nobank(MODE_SYS | PSR_IF);
    hle_schedule(r);
}

/* ---------------- HISRs ---------------- */
/* TCT_Activate_HISR A00A3074 */
void nu_activate_hisr(uint32_t h)
{
    uint32_t c = nu_rd(h + TC_HISR_COUNT);
    if (c) {
        c++;
        nu_wr(h + TC_HISR_COUNT, c ? c : 0xFFFFFFFFu);
        return;
    }
    nu_wr(h + TC_HISR_COUNT, 1);
    unsigned prio = nu_rd8(h + TC_PRIORITY);
    if (prio > 2) {
        char nm[12];
        LOGE("nu", "Activate_HISR %s %08x: priority %u > 2", nu_thread_name(h, nm), h, prio);
        prio = 2;
    }
    uint32_t tail = nu_rd(NU_HISR_TAILS + 4 * prio);
    if (tail) {
        nu_wr(tail + TC_HISR_NEXT, h);
        nu_wr(NU_HISR_TAILS + 4 * prio, h);
        return;
    }
    nu_wr(NU_HISR_HEADS + 4 * prio, h);
    nu_wr(NU_HISR_TAILS + 4 * prio, h);
    uint32_t e = nu_rd(NU_HISR_HEADS);
    if (!e) e = nu_rd(NU_HISR_HEADS + 4);
    if (!e) e = nu_rd(NU_HISR_HEADS + 8);
    nu_wr(NU_EXECUTE_HISR, e);
}

static void hle_activate_hisr(cpu_regs_t *r)
{
    nu_activate_hisr(r->r[0]);
    r->r[0] = 0;
}

/* A00A32E0 + `bx hcb->entry` (lr = NU_SLOT_HISR_RET) */
static void hisr_run(cpu_regs_t *r, uint32_t h)
{
    uint32_t cnt = nu_rd(h + TC_HISR_SVCCNT);
    if (cnt != 1 && log_once(0x4E55200000000000ull | h)) {
        char nm[12];
        LOGD("nu", "HISR %s: svc counter %u on entry (hardware: 1; 0 = ERC_System_Error(5))", nu_thread_name(h, nm), cnt);
    }
    nu_wr(h + TC_HISR_SVCCNT, 0);
    vcpu_set_control_nobank(MODE_USR | (nu_rd(NU_INT_LEVEL) & PSR_IF));
    set_pc(r, nu_rd(h + TC_HISR_ENTRY));
    r->r[14] = HLE_SLOT_ADDR(NU_SLOT_HISR_RET);
    nu_stats.hisr_runs++;
    vcpu_safe_point(r);
}

/* TCT_HISR_Shell A00A3104: entered from a HISR frame (pc = A00A3104) */
static void hle_hisr_shell(cpu_regs_t *r)
{
    uint32_t h = CUR();
    if (!h || is_task(h)) { nu_fatal(r, "TCT_HISR_Shell: current thread %08x is not a HISR", h); return; }
    hisr_run(r, h);
}

/* HISR entry returned (A00A3120..A00A31CC) */
static void hle_hisr_ret(cpu_regs_t *r)
{
    uint32_t h = CUR();
    if (!h || is_task(h)) { nu_fatal(r, "HISR return: current thread %08x is not a HISR", h); return; }
    nu_wr(h + TC_HISR_SVCCNT, 1);                    /* svc 0 */
    vcpu_set_control_nobank(MODE_SYS | PSR_IF);
    uint32_t c = nu_rd(h + TC_HISR_COUNT) - 1;
    nu_wr(h + TC_HISR_COUNT, c);
    if (c) { hisr_run(r, h); return; }
    unsigned prio = nu_rd8(h + TC_PRIORITY);
    if (prio > 2) prio = 2;
    uint32_t next;
    if (nu_rd(NU_HISR_TAILS + 4 * prio) == h) {
        nu_wr(NU_HISR_HEADS + 4 * prio, 0);
        nu_wr(NU_HISR_TAILS + 4 * prio, 0);
        next = nu_rd(NU_HISR_HEADS);
        if (!next) next = nu_rd(NU_HISR_HEADS + 4);
        if (!next) next = nu_rd(NU_HISR_HEADS + 8);
    } else {
        next = nu_rd(h + TC_HISR_NEXT);
        nu_wr(NU_HISR_HEADS + 4 * prio, next);
    }
    nu_wr(NU_EXECUTE_HISR, next);
    r->cpsr &= ~(0xF8000000u | CPSR_T);
    uint32_t sp = save_frame0(r, r->r[13], nu_hisr_shell_pc, MODE_SYS);
    nu_wr(NU_CURRENT_THREAD, 0);
    nu_vfp_suspend(h);
    nu_wr(h + TC_STACK_PTR, sp);
    nu_schedule(r);
}

/* ---------------- IRQ context (for the M1-T5 trampoline) ---------------- */
int nu_irq_enter(cpu_regs_t *r)
{
    uint32_t cnt = nu_rd(NU_INT_COUNT) + 1;
    nu_wr(NU_INT_COUNT, cnt);
    nu_stats.irq_enter++;
    if (cnt == 1) {
        uint32_t t = CUR();
        if (t) {
            uint32_t sp = save_frame1(r, vcpu_cpsr_full(r));
            nu_vfp_suspend(t);
    nu_wr(t + TC_STACK_PTR, sp);
            time_slice_save(t, false);
        }
        r->r[13] = nu_rd(NU_SYSTEM_STACK);
        r->r[10] = nu_rd(NU_SYS_SL);
    }
    vcpu_set_control_nobank(MODE_SYS | PSR_I | (vcpu.cpsr & PSR_F));
    return (int)cnt;
}

bool nu_irq_exit(cpu_regs_t *r)
{
    int32_t cnt = (int32_t)nu_rd(NU_INT_COUNT) - 1;
    if (cnt < 0) { nu_fatal(r, "nu_irq_exit: TCD_Interrupt_Count underflow"); return false; }
    nu_wr(NU_INT_COUNT, (uint32_t)cnt);
    if (cnt > 0) return false;
    nu_wr(NU_CURRENT_THREAD, 0);
    nu_schedule(r);
    return true;
}

/* ---------------- interrupt level services ---------------- */
static void hle_control_interrupts(cpu_regs_t *r)   /* A00A2910 */
{
    uint32_t old = nu_rd(NU_INT_LEVEL);
    nu_wr(NU_INT_LEVEL, r->r[0]);
    vcpu_set_if(r->r[0]);
    r->r[0] = old & PSR_IF;
    vcpu_safe_point(r);
}
static void hle_local_control_interrupts(cpu_regs_t *r)   /* A00A293C */
{
    uint32_t old = vcpu.cpsr & PSR_IF;
    vcpu_set_if(r->r[0]);
    r->r[0] = old;
    vcpu_safe_point(r);
}
static void hle_restore_interrupts(cpu_regs_t *r)   /* A00A2954 */
{
    vcpu_set_if(nu_rd(NU_INT_LEVEL));
    vcpu_safe_point(r);
}
static void hle_adjust_timer(cpu_regs_t *r)   /* TMT_Adjust_Timer A00A323C */
{
    if ((int32_t)nu_rd(TMD_TIMER) >= (int32_t)r->r[0]) nu_wr(TMD_TIMER, r->r[0]);
}

/* ---------------- helpers reached only from code the host replaced ---------------- */
static void hle_ctx_hook(cpu_regs_t *r)   /* A00A3294 called directly: hook only (the original also sets sp) */
{
    uint32_t t = CUR();
    if (t) ctx_hook(t);
}
static void hle_hisr_enter_user(cpu_regs_t *r)   /* A00A32E0 called directly */
{
    uint32_t h = r->r[0], c = nu_rd(h + TC_HISR_SVCCNT);
    if (!c) {                                         /* firmware: ERC_System_Error(5) */
        r->r[0] = 5;
        set_pc(r, NU_ADDR_ERC);
        return;
    }
    nu_wr(h + TC_HISR_SVCCNT, --c);
    uint32_t ctl = (vcpu.cpsr & PSR_MODE) | (nu_rd(NU_INT_LEVEL) & PSR_IF);
    if (!c) ctl = (ctl & ~PSR_MODE) | MODE_USR;
    vcpu_set_control_nobank(ctl);
}
static void hle_unexpected(cpu_regs_t *r, const char *name, const char *why)
{
    nu_fatal(r, "%s called from lr=%08x: %s", name, r->r[14], why);
}
static void hle_ctx_save(cpu_regs_t *r)
{ hle_unexpected(r, "TCT_Interrupt_Context_Save", "ITCM LISR wrapper ran; the host IRQ trampoline (M1-T5) must replace ITCM 0x1C8"); }
static void hle_ctx_restore(cpu_regs_t *r)
{ hle_unexpected(r, "TCT_Interrupt_Context_Restore", "ITCM LISR wrapper ran; use nu_irq_exit"); }
static void hle_resume_irq(cpu_regs_t *r) { hle_unexpected(r, "A00A3338 (type-1 frame return)", "only TCT_Schedule jumps here"); }
static void hle_resume_irq_nested(cpu_regs_t *r) { hle_unexpected(r, "A00A3370 (nested IRQ return)", "only Context_Restore jumps here"); }
static void hle_resume_solicited(cpu_regs_t *r) { hle_unexpected(r, "A00A33D0 (type-0 frame return)", "only TCT_Schedule jumps here"); }

/* ERC_System_Error A009D4B0 probe (optional hle.tsv row): log, then run the original body.  The patched entry
 * overwrote `push {r3,r4,r5,lr}; ldr r5,[pc,#88]` — emulate both and continue at A009D4B8. */
static void hle_erc(cpu_regs_t *r)
{
    char nm[12];
    nu_stats.erc_calls++;
    LOGE("nu", "ERC_System_Error(%u) from lr=%08x thread %s", r->r[0], r->r[14], nu_thread_name(CUR(), nm));
    log_guest_state(LOG_ERR, "nu", r);
    uint32_t sp = r->r[13] - 16;
    nu_wr(sp, r->r[3]);
    nu_wr(sp + 4, r->r[4]);
    nu_wr(sp + 8, r->r[5]);
    nu_wr(sp + 12, r->r[14]);
    r->r[13] = sp;
    r->r[5] = nu_rd(0xA009D514);
    set_pc(r, 0xA009D4B8);
}

HLE_STUB("TCT_Control_Interrupts", hle_control_interrupts, 0);
HLE_STUB("TCT_Local_Control_Interrupts", hle_local_control_interrupts, 0);
HLE_STUB("TCT_Restore_Interrupts", hle_restore_interrupts, 0);
HLE_STUB("TCT_Schedule", hle_schedule, 0);
HLE_STUB("TCT_Control_To_System", hle_ctl_to_system, 0);
HLE_STUB("TCT_Signal_Exit", hle_signal_exit, 0);
HLE_STUB("TCT_Protect", hle_protect, 0);
HLE_STUB("TCT_Unprotect", hle_unprotect, 0);
HLE_STUB("TCT_Unprotect_Specific", hle_unprotect_specific, 0);
HLE_STUB("TCT_Protect_Switch", hle_protect_switch, 0);
HLE_STUB("TCT_Schedule_Protected", hle_sched_protected, 0);
HLE_STUB("TCT_Interrupt_Context_Save", hle_ctx_save, 0);
HLE_STUB("TCT_Interrupt_Context_Restore", hle_ctx_restore, 0);
HLE_STUB("TCT_Activate_HISR", hle_activate_hisr, 0);
HLE_STUB("TCT_HISR_Shell", hle_hisr_shell, 0);
HLE_STUB("TMT_Adjust_Timer", hle_adjust_timer, 0);
HLE_STUB("nu_thread_ctx_hook", hle_ctx_hook, 0);
HLE_STUB("nu_hisr_enter_user", hle_hisr_enter_user, 0);
HLE_STUB("nu_resume_irq_frame", hle_resume_irq, 0);
HLE_STUB("nu_resume_irq_frame_nested", hle_resume_irq_nested, 0);
HLE_STUB("nu_start_scheduler", hle_start_scheduler, 0);
HLE_STUB("nu_resume_solicited_frame", hle_resume_solicited, 0);
HLE_STUB("ERC_System_Error", hle_erc, 0);

/* ---------------- diagnostics ---------------- */
static void dump_list(int lvl, uint32_t head_ptr, bool tasks)
{
    uint32_t head = nu_rd(head_ptr), n = head;
    char nm[12];
    for (int i = 0; n && i < 256; i++) {
        if (tasks)
            log_msg(lvl, "nu", "  T %08x %-8s st=%u prio=%3u sched=%u stk=%08x-%08x entry=%08x", n, nu_thread_name(n, nm),
                    nu_rd8(n + TC_STATUS), nu_rd8(n + TC_PRIORITY), nu_rd(n + TC_SCHEDULED), nu_rd(n + TC_STACK_START),
                    nu_rd(n + TC_STACK_END), nu_rd(n + TC_TASK_ENTRY));
        else
            log_msg(lvl, "nu", "  H %08x %-8s prio=%u sched=%u stk=%08x entry=%08x", n, nu_thread_name(n, nm),
                    nu_rd8(n + TC_PRIORITY), nu_rd(n + TC_SCHEDULED), nu_rd(n + TC_STACK_START), nu_rd(n + TC_HISR_ENTRY));
        n = nu_rd(n + 4);                               /* CS_NODE: previous, next */
        if (n == head) break;
    }
}

void nu_dump_threads(int lvl)
{
    log_msg(lvl, "nu", "tasks (%u):", nu_rd(NU_TOTAL_TASKS));
    dump_list(lvl, NU_CREATED_TASKS, true);
    log_msg(lvl, "nu", "HISRs (%u):", nu_rd(NU_TOTAL_HISRS));
    dump_list(lvl, NU_CREATED_HISRS, false);
}

static void nu_exit_stats(void)
{
    char nm[12];
    if (!nu_stats.dispatch && !nu_stats.ctl_to_sys) return;
    LOGI("nu", "dispatches %llu (frame0 %llu, frame1 %llu), control_to_system %llu, protect blocks %llu, HISR runs %llu, "
         "idle waits %llu, irq enters %llu, ERC %llu; current %s", (unsigned long long)nu_stats.dispatch,
         (unsigned long long)nu_stats.dispatch_t0, (unsigned long long)nu_stats.dispatch_t1,
         (unsigned long long)nu_stats.ctl_to_sys, (unsigned long long)nu_stats.protect_block,
         (unsigned long long)nu_stats.hisr_runs, (unsigned long long)nu_stats.idle_waits,
         (unsigned long long)nu_stats.irq_enter, (unsigned long long)nu_stats.erc_calls, nu_thread_name(CUR(), nm));
    if (sched_started) nu_dump_threads(LOG_INFO);
}

void vcpu_init(void);
void swi_init(void);
static int nu_init(void)
{
    hle_bind_fn(NU_SLOT_SCHED, (void *)nu_schedule, 0, "<nu system context>");
    hle_bind_fn(NU_SLOT_RETRY, (void *)hle_protect_retry, 0, "<nu protect retry>");
    hle_bind_fn(NU_SLOT_HISR_RET, (void *)hle_hisr_ret, 0, "<nu HISR return>");
    vcpu_init();
    swi_init();
    at_exit_hook(nu_exit_stats);
    return 0;
}
EL71_DEVICE(nucleus, .init = nu_init, .prio = 1);
