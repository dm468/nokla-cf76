/* tests/test_nucleus.c — M1-T4 synthetic test: two Nucleus tasks and a HISR switching on native Nucleus frames
 * through the HLE'd TCT (nucleus.c), plus vcpu mask helpers and register banking.
 * Layout: blob at 0xA8400000, TCBs/log at 0xA8500000 (must match tests/blob_nucleus.S). */
#define _GNU_SOURCE
#include <string.h>
#include "test.h"
#include "hle.h"
#include "vcpu.h"
#include "nucleus.h"

extern char nb_start[], nb_end[], nb_task_a[], nb_task_b[], nb_hisr_h[], nb_mask[];

#define NBLOB  0xA8400000u
#define TCB_A  0xA8500000u
#define TCB_B  0xA8500200u
#define HCB_H  0xA8500400u
#define PROT   0xA8500600u
#define LOGIDX 0xA8500700u
#define LOGBUF 0xA8500704u
#define STK_A  0xA8510000u   /* stacks: [top-0x2000, top) */
#define STK_B  0xA8520000u
#define STK_H  0xA8530000u
#define SYSSTK 0xA8540000u

static uint32_t NB(const char *sym) { return NBLOB + (uint32_t)(sym - nb_start); }   /* keeps Thumb bit0 */
#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))

static const unsigned tct_slots[][2] = { { 1, 0 }, { 2, 0 }, { 3, 0 }, { 4, 0 }, { 5, 0 }, { 6, 0 }, { 7, 0 }, { 8, 0 },
    { 9, 0 }, { 10, 0 }, { 11, 0 }, { 14, 0 }, { 15, 0 }, { 16, 0 }, { 21, 0 }, { 24, 0 }, { 32, 0 }, { 33, 0 } };
static const char *tct_names[] = { "TCT_Control_Interrupts", "TCT_Local_Control_Interrupts", "TCT_Restore_Interrupts",
    "TCT_Schedule", "TCT_Control_To_System", "TCT_Signal_Exit", "TCT_Protect", "TCT_Unprotect", "TCT_Unprotect_Specific",
    "TCT_Protect_Switch", "TCT_Schedule_Protected", "TCT_Activate_HISR", "TCT_HISR_Shell", "TMT_Adjust_Timer",
    "nu_get_cpsr", "nu_set_cpsr", "irq_save", "irq_restore" };

/* host side of the test: simulated IRQ and a probe called from the HISR */
static uint32_t probe_cpsr, probe_cur, probe_n, irq_sp;
static int irq_level_seen;
static void t_irq(cpu_regs_t *r)
{
    irq_level_seen = nu_irq_enter(r);
    irq_sp = r->r[13];
    W(NU_EXECUTE_TASK) = TCB_B;
    nu_irq_exit(r);
}
static void t_probe(cpu_regs_t *r) { probe_cpsr = vcpu.cpsr; probe_cur = W(NU_CURRENT_THREAD); probe_n++; }
HLE_STUB("test_nu_irq", t_irq, 0);
HLE_STUB("test_nu_probe", t_probe, 0);

static void bind_all(void)
{
    for (unsigned i = 0; i < ARRAY_SIZE(tct_names); i++) CHECK_EQ(hle_bind(tct_slots[i][0], tct_names[i]), 0);
    CHECK_EQ(hle_bind(300, "test_nu_irq"), 0);
    CHECK_EQ(hle_bind(301, "test_nu_probe"), 0);
}

static void mk_thread(uint32_t t, const char *name, uint32_t id, unsigned prio, uint32_t top, uint32_t ctx)
{
    memset((void *)(uintptr_t)t, 0, 0x100);
    W(t + TC_ID) = id;
    memcpy((void *)(uintptr_t)(t + TC_NAME), name, strlen(name));
    *(volatile uint8_t *)(uintptr_t)(t + TC_PRIORITY) = prio;
    W(t + TC_STACK_START) = top - 0x2000;
    W(t + TC_STACK_END) = top - 4;
    W(t + TC_STACK_SIZE) = 0x2000;
    W(id == NU_ID_TASK ? t + TC_TASK_CTX : t + TC_HISR_CTX) = ctx;
}

/* as TCT_Build_Task_Stack A00A2978: type-1 frame, USR, sl = stack start */
static void build_task_stack(uint32_t t, uint32_t entry, uint32_t r0)
{
    uint32_t top = W(t + TC_STACK_END) & ~7u, sp = top - 0x48;
    uint32_t w[18] = { 1, MODE_USR | ((entry & 1) ? CPSR_T : 0), r0 };
    w[2 + 10] = W(t + TC_STACK_START);   /* sl */
    w[2 + 11] = top; w[2 + 12] = top;    /* fp, ip */
    w[15] = top;                         /* sp */
    w[16] = 0;                           /* lr */
    w[17] = entry & ~1u;
    memcpy((void *)(uintptr_t)sp, w, sizeof w);
    W(t + TC_STACK_PTR) = sp;
}

/* as TCT_Build_HISR_Stack A00A2A2C: type-0 frame, pc = HISR shell */
static void build_hisr_stack(uint32_t h, uint32_t entry)
{
    uint32_t top = W(h + TC_STACK_END) & ~7u, sp = top - 0x30;
    uint32_t w[12] = { 0, MODE_SYS };
    w[11] = nu_hisr_shell_pc;
    memcpy((void *)(uintptr_t)sp, w, sizeof w);
    W(h + TC_STACK_PTR) = sp;
    W(h + TC_HISR_ENTRY) = entry;
    W(h + TC_HISR_SVCCNT) = 1;
}

TEST(nucleus_tasks_hisr)
{
    bind_all();
    guest_load_blob(NBLOB, nb_start, nb_end);
    memset((void *)(uintptr_t)0xA8D95700u, 0, 0x600);     /* TCD_* globals */
    memset((void *)(uintptr_t)0xA8E2A570u, 0, 0x40);      /* TMD_* */
    W(NU_THREAD_CTX) = 0;
    W(NU_SYSTEM_STACK) = SYSSTK;
    W(NU_SYS_SL) = SYSSTK - 0x400;
    W(TMD_TIME_SLICE_STATE) = 1;
    W(LOGIDX) = 0;
    memset((void *)(uintptr_t)LOGBUF, 0, 64);
    W(PROT) = 0; W(PROT + 4) = 0;
    nu_hisr_shell_pc = HLE_SLOT_ADDR(15);
    mk_thread(TCB_A, "TASK_A", NU_ID_TASK, 10, STK_A, 0xC0A);
    mk_thread(TCB_B, "TASK_B", NU_ID_TASK, 20, STK_B, 0xC0B);
    mk_thread(HCB_H, "HISR_H", 0x48495352u, 1, STK_H, 0xC0C);
    build_task_stack(TCB_A, NB(nb_task_a), 0x1111);
    build_task_stack(TCB_B, NB(nb_task_b), 0);
    build_hisr_stack(HCB_H, NB(nb_hisr_h));
    W(NU_EXECUTE_TASK) = TCB_A;
    nu_stats_t s0 = nu_stats;
    probe_n = 0;

    test_arm_fatal();
    uint32_t ret = hle_call_guest(HLE_SLOT_ADDR(NU_SLOT_SCHED), NULL, 0, SYSSTK);
    CHECK_EQ(ret, 0x600D);
    CHECK_EQ(test_fatal_count, 0);
    if (test_fatal_count) printf("  stop: %s\n", test_fatal_what);
    const char *log = (const char *)(uintptr_t)LOGBUF;
    printf("  switch log: \"%s\"\n", log);
    CHECK(!strcmp(log, "aphhAPbIqr"));
    /* HISR ran twice in USR with IRQs enabled, as the current thread */
    CHECK_EQ(probe_n, 2);
    CHECK_EQ(probe_cpsr & (PSR_MODE | PSR_I), MODE_USR);
    CHECK_EQ(probe_cur, HCB_H);
    CHECK_EQ(W(HCB_H + TC_HISR_COUNT), 0);
    CHECK_EQ(W(NU_EXECUTE_HISR), 0);
    CHECK_EQ(W(NU_HISR_HEADS + 4), 0);
    CHECK_EQ(W(NU_HISR_TAILS + 4), 0);
    CHECK_EQ(W(HCB_H + TC_HISR_SVCCNT), 1);
    /* HISR frame rebuilt for the next activation: type 0, pc = shell, at the same spot */
    CHECK_EQ(W(HCB_H + TC_STACK_PTR), (STK_H - 4 - 0x30) & ~7u);
    CHECK_EQ(W(W(HCB_H + TC_STACK_PTR) + 44), HLE_SLOT_ADDR(15));
    /* IRQ entry: level 1, system stack */
    CHECK_EQ(irq_level_seen, 1);
    CHECK_EQ(irq_sp, SYSSTK);
    CHECK_EQ(W(NU_INT_COUNT), 0);
    /* final state: A current (returned to host from A), protection free, dispatch hook = A's context */
    CHECK_EQ(W(NU_CURRENT_THREAD), TCB_A);
    CHECK_EQ(W(PROT), 0);
    CHECK_EQ(W(TCB_A + TC_PROTECT), 0);
    CHECK_EQ(W(TCB_B + TC_PROTECT), 0);
    CHECK_EQ(W(NU_THREAD_CTX), 0xC0A);
    /* dispatch counts: A 4x (start, after HISR, after B blocked, after B yields), B 2x, H 1x */
    CHECK_EQ(W(TCB_A + TC_SCHEDULED), 4);
    CHECK_EQ(W(TCB_B + TC_SCHEDULED), 2);
    CHECK_EQ(W(HCB_H + TC_SCHEDULED), 1);
    CHECK_EQ(nu_stats.dispatch - s0.dispatch, 7);
    CHECK_EQ(nu_stats.dispatch_t1 - s0.dispatch_t1, 3);   /* A start, B start, A after IRQ */
    CHECK_EQ(nu_stats.protect_block - s0.protect_block, 1);
    CHECK_EQ(nu_stats.hisr_runs - s0.hisr_runs, 2);
    /* B is parked in a type-0 frame of Control_To_System */
    CHECK_EQ(W(W(TCB_B + TC_STACK_PTR)), 0);
    nu_hisr_shell_pc = NU_ADDR_HISR_SHELL;
}

TEST(nucleus_mask_helpers)
{
    bind_all();
    guest_load_blob(NBLOB, nb_start, nb_end);
    uint32_t saved = vcpu.cpsr;
    vcpu.cpsr = MODE_SYS;                    /* I=F=0 */
    uint32_t v = hle_call_guest(NB(nb_mask), NULL, 0, STK_A - 0x100);
    CHECK_EQ(v >> 16, 0);                    /* irq_save returned old I/F = 0 */
    CHECK_EQ((v >> 8) & 0xFF, 0xDF);         /* inside: SYS | I | F */
    CHECK_EQ(v & 0xFF, 0x1F);                /* restored */
    vcpu.cpsr = MODE_USR | PSR_I;
    v = hle_call_guest(NB(nb_mask), NULL, 0, STK_A - 0x100);
    CHECK_EQ(v >> 16, 0x80);
    CHECK_EQ((v >> 8) & 0xFF, 0xD0);         /* mode stays USR */
    CHECK_EQ(v & 0xFF, 0x90);
    CHECK_EQ(vcpu.cpsr, MODE_USR | PSR_I);
    vcpu.cpsr = saved;
}

TEST(nucleus_vcpu_banking)
{
    uint32_t saved = vcpu.cpsr;
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    vcpu.cpsr = MODE_SVC | PSR_IF;
    /* reset code: per-mode stacks, ends in SYS */
    static const uint32_t modes[] = { 0xDB, 0xD7, 0xD1, 0xD2, 0xD3, 0xDF };
    for (unsigned i = 0; i < ARRAY_SIZE(modes); i++) {
        vcpu_write_control(&r, modes[i]);
        r.r[13] = 0x82000 + 0x100 * i;
    }
    CHECK_EQ(vcpu.cpsr, 0xDF);
    r.r[8] = 0x88;
    vcpu_write_control(&r, 0xD3);            /* back to SVC: its own sp */
    CHECK_EQ(r.r[13], 0x82400);
    vcpu_write_control(&r, 0xD1);            /* FIQ: banked sp and r8 */
    CHECK_EQ(r.r[13], 0x82200);
    r.r[8] = 0xF8;
    vcpu_write_control(&r, 0xDF);
    CHECK_EQ(r.r[13], 0x82500);
    CHECK_EQ(r.r[8], 0x88);
    vcpu_write_control(&r, 0x10);            /* SYS -> USR shares the bank */
    CHECK_EQ(r.r[13], 0x82500);
    vcpu.cpsr = saved;
}

TEST(nucleus_activate_hisr_queues)
{
    const uint32_t h0 = 0xA8500800u, h1a = 0xA8500900u, h1b = 0xA8500A00u;
    memset((void *)(uintptr_t)0xA8D95BB0u, 0, 0x1C);     /* heads, tails, execute_hisr */
    mk_thread(h0, "H0", 0x48495352u, 0, STK_H, 0);
    mk_thread(h1a, "H1A", 0x48495352u, 1, STK_H, 0);
    mk_thread(h1b, "H1B", 0x48495352u, 1, STK_H, 0);
    nu_activate_hisr(h1a);
    CHECK_EQ(W(NU_EXECUTE_HISR), h1a);
    nu_activate_hisr(h1b);                                 /* appended behind h1a, execute unchanged */
    CHECK_EQ(W(NU_EXECUTE_HISR), h1a);
    CHECK_EQ(W(h1a + TC_HISR_NEXT), h1b);
    CHECK_EQ(W(NU_HISR_TAILS + 4), h1b);
    nu_activate_hisr(h0);                                  /* higher priority list wins */
    CHECK_EQ(W(NU_EXECUTE_HISR), h0);
    nu_activate_hisr(h0);
    CHECK_EQ(W(h0 + TC_HISR_COUNT), 2);
    W(h0 + TC_HISR_COUNT) = 0xFFFFFFFFu;
    nu_activate_hisr(h0);                                  /* saturates */
    CHECK_EQ(W(h0 + TC_HISR_COUNT), 0xFFFFFFFFu);
    memset((void *)(uintptr_t)0xA8D95BB0u, 0, 0x1C);
}
