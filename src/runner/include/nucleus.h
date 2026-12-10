/* nucleus.h — Nucleus PLUS TCT/TMT in host C (DESIGN §4.2, D §1.2, §6 A; M1-T4).
 *
 * Model 1 ("Nucleus as is"): the firmware's C kernel (TCC/TCS/TMC/..., GBS) runs natively; the host replaces
 * only the assembler TCT layer.  Threads are green threads inside thread F: switching = save a native Nucleus
 * frame on the guest thread stack, tcb+0x2C = sp, pick the next thread, restore its frame into the HLE register
 * set (cpu_regs_t) — the generic HLE return path (hle_asm.S) then loads every register incl. sp/pc.
 *
 * Native stack frames (bit-exact with the firmware, so TCT_Build_*_Stack and the C kernel stay untouched):
 *   type 0 (solicited, 0x30): [0][cpsr][r4..r12][pc]
 *   type 1 (interrupt, 0x48): [1][cpsr][r0..r12][sp][lr][pc]
 * cpsr in frames = full guest CPSR (flags, T, I/F, mode); restoring sets vcpu.cpsr from it.
 *
 * The scheduler never runs on the guest system stack: "system context" (no current thread) is represented by
 * pc = HLE slot NU_SLOT_SCHED, sp = *TCD_System_Stack, mode SYS.  An IRQ taken there saves nothing (CUR == 0),
 * and its Context_Restore schedules again — like the firmware's spin loop in TCT_Schedule.
 *
 * IRQ entry/exit for the trampoline (M1-T5), equivalent of TCT_Interrupt_Context_Save / _Restore:
 *   int  nu_irq_enter(r): TCD_Interrupt_Count++; on level 1 with a current thread pushes a type-1 frame of r on
 *        its stack (tcb+0x2C, time-slice bookkeeping as A00A2F78..A00A2FFC); then r->sp = system stack,
 *        r10 = *A8F6852C, vcpu mode SYS with I=1.  Returns the new nesting level; for level > 1 r is untouched
 *        (the trampoline keeps the interrupted state itself).
 *   bool nu_irq_exit(r):  TCD_Interrupt_Count--; at 0: TCD_Current_Thread = 0 and schedule into r (true).
 *        Nested (> 0): returns false, the trampoline resumes its saved state.
 * Other entry points for T5: nu_activate_hisr(hcb) (= TCT_Activate_HISR; for the C tick D §1.4).
 */
#pragma once
#include "el71.h"

/* ---- firmware globals (sw45, D §1.1; literals at A00A28D0..A00A290C) ---- */
#define NU_CREATED_TASKS   0xA8D95774u
#define NU_TOTAL_TASKS     0xA8D95778u
#define NU_EXECUTE_TASK    0xA8D95BA4u
#define NU_CREATED_HISRS   0xA8D95BA8u
#define NU_TOTAL_HISRS     0xA8D95BACu
#define NU_HISR_HEADS      0xA8D95BB0u   /* [3] */
#define NU_HISR_TAILS      0xA8D95BBCu   /* [3] */
#define NU_EXECUTE_HISR    0xA8D95BC8u
#define NU_CURRENT_THREAD  0xA8D95BCCu
#define NU_SYSTEM_STACK    0xA8D95BD0u
#define NU_INT_COUNT       0xA8D95C10u
#define NU_INT_LEVEL       0xA8D95C38u
#define NU_SYS_SL          0xA8F6852Cu   /* value for sl on the system stack */
#define NU_THREAD_CTX      0xA8EA9924u   /* Siemens dispatch hook target (A00A3294) */
#define TMD_SYSTEM_CLOCK   0xA8E2A574u
#define TMD_TIMER          0xA8E2A57Cu
#define TMD_TIMER_STATE    0xA8E2A580u
#define TMD_TIME_SLICE     0xA8E2A584u
#define TMD_TIME_SLICE_TASK 0xA8E2A588u
#define TMD_TIME_SLICE_STATE 0xA8E2A58Cu
#define TMD_HISR           0xA8E2A590u

/* firmware code addresses */
#define NU_ADDR_HISR_SHELL 0xA00A3104u   /* written as pc into HISR frames (patched -> HLE TCT_HISR_Shell) */
#define NU_ADDR_ERC        0xA009D4B0u   /* ERC_System_Error */

/* TCB / HCB fields */
#define TC_ID          0x0C   /* 'TASK' 0x5441534B / 'HISR' */
#define TC_NAME        0x10
#define TC_STATUS      0x18
#define TC_PRIORITY    0x1A   /* byte */
#define TC_SCHEDULED   0x1C
#define TC_CUR_SLICE   0x20
#define TC_STACK_START 0x24
#define TC_STACK_END   0x28
#define TC_STACK_PTR   0x2C
#define TC_STACK_SIZE  0x30
#define TC_STACK_MIN   0x34
#define TC_PROTECT     0x38
#define TC_SAVED_SP    0x3C   /* task: saved sp before signal frame;  HISR: active_next */
#define TC_HISR_NEXT   0x3C
#define TC_TIME_SLICE  0x40   /* task;  HISR: activation count */
#define TC_HISR_COUNT  0x40
#define TC_HISR_ENTRY  0x44
#define TC_TASK_ENTRY  0x5C
#define TC_HISR_SVCCNT 0x5C   /* Siemens svc-0 nesting counter (HISR) */
#define TC_HISR_CTX    0x60
#define TC_TASK_SVCCNT 0xAC
#define TC_TASK_CTX    0xB0
#define NU_ID_TASK     0x5441534Bu

/* runner-reserved HLE slots used by nucleus.c (hle.h reserves 496..511) */
#define NU_SLOT_SCHED       508   /* "system context": entering it runs the scheduler */
#define NU_SLOT_RETRY       509   /* resume point of a blocked TCT_Protect / Protect_Switch */
#define NU_SLOT_HISR_RET    510   /* return address given to HISR entry functions */

extern uint32_t nu_hisr_shell_pc;   /* default NU_ADDR_HISR_SHELL; tests without an image override it */

int  nu_irq_enter(cpu_regs_t *r);
bool nu_irq_exit(cpu_regs_t *r);
void nu_activate_hisr(uint32_t hcb);
/* run the scheduler into r (system context -> next thread, or idle wait) */
void nu_schedule(cpu_regs_t *r);
/* guest VFP copy (hle_guest_vfp) per thread: stored when a thread is suspended, loaded when it is dispatched */
void nu_vfp_suspend(uint32_t tcb);
void nu_vfp_resume(uint32_t tcb);
/* current thread name (8 chars max) into buf; "-" if none */
const char *nu_thread_name(uint32_t tcb, char *buf);
void nu_dump_threads(int lvl);

typedef struct nu_stats {
    uint64_t dispatch, dispatch_t0, dispatch_t1, ctl_to_sys, protect_block, hisr_runs, idle_waits, irq_enter;
    uint64_t erc_calls;
} nu_stats_t;
extern nu_stats_t nu_stats;

/* guest memory access for host code: DTCM/ITCM shadow aware (0x27FC system stack is in DTCM) */
uint32_t nu_rd(uint32_t a);
void nu_wr(uint32_t a, uint32_t v);
