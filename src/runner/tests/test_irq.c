/* tests/test_irq.c — M1-T5: VIC model, async IRQ delivery into a spinning Nucleus task (TPU INT0 + GPTU1 T0
 * from host timers through thread H and SIGRTMIN), --sync-irq-only, --vtime, STM/RTC basics.
 * Layout: blob at 0xA8600000, counters 0xA8680000 (must match tests/blob_irq.S). */
#define _GNU_SOURCE
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "test.h"
#include "hle.h"
#include "vcpu.h"
#include "nucleus.h"
#include "vic.h"
#include "dev.h"
#include "irq.h"
#include "timers.h"
#include "cpu_regs.h"

extern char ib_start[], ib_end[], ib_task[], ib_handler[];

#define IBLOB  0xA8600000u
#define CNT    0xA8680000u
#define CTL    0xA8680400u
#define TCB_T  0xA8690000u
#define STK_T  0xA86A0000u
#define SYSSTK 0xA86B0000u
#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))

static uint32_t IB(const char *sym) { return IBLOB + (uint32_t)(sym - ib_start); }

static void mmio_w(uint32_t a, uint32_t v)
{
    const mmio_region_t *m = mmio_find(a);
    if (m) m->ops->write(m->opaque, a - m->base, v, 4);
}
static uint32_t mmio_r(uint32_t a)
{
    const mmio_region_t *m = mmio_find(a);
    return m ? m->ops->read(m->opaque, a - m->base, 4) : 0xDEADBEEF;
}

static void set_line(unsigned n, unsigned type, uint32_t handler, unsigned prio)
{
    uint32_t a = 0x2E38 + n, w = nu_rd(a & ~3u);
    unsigned sh = (a & 3) * 8;
    nu_wr(a & ~3u, (w & ~(0xFFu << sh)) | (type << sh));
    nu_wr(0x2ED8 + 4 * n, handler);
    mmio_w(PMB8876_VIC_BASE + VIC_CON0 + 4 * n, prio);
}

TEST(irq_vic_model)
{
    mmio_w(PMB8876_VIC_BASE + VIC_CON0 + 4 * 10, 3);
    mmio_w(PMB8876_VIC_BASE + VIC_CON0 + 4 * 20, 5);
    mmio_w(PMB8876_VIC_BASE + VIC_CON0 + 4 * 21, 5);
    CHECK_EQ(vic_priority(20), 5);
    CHECK_EQ(vic_pending(), -1);
    irq_raise(10);
    CHECK_EQ(vic_pending(), 10);
    irq_raise(21);
    irq_raise(20);
    CHECK_EQ(vic_pending(), 20);                      /* same priority: lower line wins */
    CHECK_EQ(mmio_r(PMB8876_VIC_BASE + VIC_IRQ_CON) & 0xFF, 20);
    CHECK_EQ(vic_take(), 20);
    CHECK_EQ(vic_depth(), 1);
    CHECK_EQ(vic_pending(), -1);                      /* 21 (5) and 10 (3) masked by the frame of prio 5 */
    irq_lower(20);
    vic_ack();
    CHECK_EQ(vic_pending(), 21);
    irq_lower(21);
    CHECK_EQ(vic_pending(), 10);
    mmio_w(PMB8876_VIC_BASE + VIC_IRQ_CON, 4u << 24);  /* mask priority <= 4 */
    CHECK_EQ(vic_pending(), -1);
    mmio_w(PMB8876_VIC_BASE + VIC_IRQ_CON, 0);
    CHECK_EQ(vic_pending(), 10);
    irq_lower(10);
    CHECK_EQ(vic_pending(), -1);
    static const unsigned ls[] = { 10, 20, 21 };
    for (unsigned i = 0; i < 3; i++) mmio_w(PMB8876_VIC_BASE + VIC_CON0 + 4 * ls[i], 0);
}

static int wd_fired;
static void wd_cb(void *o) { (void)o; wd_fired++; W(CTL + 8) = 1; }

static void setup_task(void)
{
    guest_load_blob(IBLOB, ib_start, ib_end);
    memset((void *)(uintptr_t)CNT, 0, 0x410);
    memset((void *)(uintptr_t)0xA8D95700u, 0, 0x600);     /* TCD_* globals */
    memset((void *)(uintptr_t)0xA8E2A570u, 0, 0x40);      /* TMD_* */
    W(NU_SYSTEM_STACK) = SYSSTK;
    W(NU_SYS_SL) = SYSSTK - 0x400;
    W(TMD_TIME_SLICE_STATE) = 1;
    W(TMD_TIMER_STATE) = 1;
    memset((void *)(uintptr_t)TCB_T, 0, 0x100);
    W(TCB_T + TC_ID) = NU_ID_TASK;
    memcpy((void *)(uintptr_t)(TCB_T + TC_NAME), "IRQTEST", 7);
    W(TCB_T + TC_STACK_START) = STK_T - 0x2000;
    W(TCB_T + TC_STACK_END) = STK_T - 4;
    uint32_t top = STK_T - 8, sp = top - 0x48;
    uint32_t w[18] = { 1, MODE_USR };                    /* type-1 frame, USR, I=0 */
    w[15] = top;
    w[17] = IB(ib_task);
    memcpy((void *)(uintptr_t)sp, w, sizeof w);
    W(TCB_T + TC_STACK_PTR) = sp;
    W(NU_EXECUTE_TASK) = TCB_T;
}

/* program TPU like A07FE55C (tick) and GPTU1 like the TM service A00A3554/A00A3660 (1 ms periodic T0) */
static void start_sources(bool tpu, bool gptu)
{
    if (tpu) {
        uint32_t b = PMB8876_TPU_BASE;
        mmio_w(b + TPU_CLC, 0x100);
        mmio_w(b + TPU_GSMCLK1, 1);
        mmio_w(b + TPU_GSMCLK2, 4);
        mmio_w(b + TPU_GSMCLK3, 2);
        mmio_w(b + TPU_OVERFLOW, 0x270F);
        mmio_w(b + TPU_INT0, 0);
        mmio_w(b + TPU_INT1, 0x7530);
        mmio_w(b + TPU_SRC0, 0x4000 | 0x1000);           /* CLRR | SRE */
        mmio_w(b + TPU_PARAM, 3);
    }
    if (gptu) {
        uint32_t b = PMB8876_GPTU1_BASE;
        mmio_w(b + GPTU_CLC, 0x134);
        mmio_w(b + GPTU_T012RUN, 0x4400);
        mmio_w(b + GPTU_T01IRS, 0x5077FCFC);
        mmio_w(b + GPTU_T01OTS, 0x0FFF0FFF);
        mmio_w(b + GPTU_T2CON, 0x104);
        mmio_w(b + GPTU_SRSEL, 0x7EC);
        mmio_w(b + GPTU_T0RDCBA, (uint32_t)-26000);
        mmio_w(b + GPTU_T0DCBA, (uint32_t)-26000);
        mmio_w(b + GPTU_SRC7, 0x1000);
        mmio_w(b + GPTU_T012RUN, mmio_r(b + GPTU_T012RUN) | 0xF);
    }
}

static void stop_sources(void)
{
    mmio_w(PMB8876_TPU_BASE + TPU_PARAM, 0);
    mmio_w(PMB8876_TPU_BASE + TPU_SRC0, 0x4000);
    mmio_w(PMB8876_GPTU1_BASE + GPTU_T012RUN, 0x4400);
    mmio_w(PMB8876_GPTU1_BASE + GPTU_SRC7, 0x4000);
    set_line(119, 0, 0, 0);
    set_line(100, 0, 0, 0);
}

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + t.tv_nsec;
}

TEST(irq_async_task)
{
    setup_task();
    set_line(119, 2, IB(ib_handler), 8);
    set_line(100, 2, IB(ib_handler), 1);
    W(CTL + 0) = 20;       /* TPU ticks */
    W(CTL + 4) = 50;       /* GPTU1 1 ms events */
    wd_fired = 0;
    htimer_t *wd = htimer_new("test-watchdog", wd_cb, NULL);
    htimer_mod_in(wd, 3000000000ull);
    irq_stats_t s0 = irq_stats;
    nu_stats_t n0 = nu_stats;
    start_sources(true, true);
    uint64_t t0 = now_ns();
    test_arm_fatal();
    uint32_t ret = hle_call_guest(HLE_SLOT_ADDR(NU_SLOT_SCHED), NULL, 0, SYSSTK);
    double dt = (now_ns() - t0) / 1e9;
    htimer_stop(wd);
    stop_sources();
    CHECK_EQ(ret, 0x600D);
    CHECK_EQ(test_fatal_count, 0);
    CHECK(!wd_fired);
    uint32_t n119 = W(CNT + 4 * 119), n100 = W(CNT + 4 * 100);
    printf("  %.3f s: TPU IRQs %u, GPTU1 IRQs %u, task loops %u; entries async %llu sync %llu, SIGRTMIN %llu "
           "(deferred %llu), H kicks %llu, dispatches %llu\n", dt, n119, n100, W(CTL + 12),
           (unsigned long long)(irq_stats.taken_async - s0.taken_async), (unsigned long long)(irq_stats.taken_sync - s0.taken_sync),
           (unsigned long long)(irq_stats.sig_total - s0.sig_total), (unsigned long long)(irq_stats.sig_deferred - s0.sig_deferred),
           (unsigned long long)(irq_stats.kicks - s0.kicks), (unsigned long long)(nu_stats.dispatch - n0.dispatch));
    CHECK(n119 >= 20 && n100 >= 50);
    CHECK(irq_stats.taken_async - s0.taken_async >= 20);   /* the task never reaches a safe point */
    CHECK_EQ(irq_stats.async_with_i, 0);
    CHECK_EQ(nu_rd(NU_INT_COUNT), 0);
    CHECK(dt > 0.05);                                      /* 50 x 1 ms at least */
    /* the TPU frame is 10000 ticks at fSYS/RMC/L*K/6: 4.615 ms at 52 MHz, 9.23 ms at 26 MHz (no CGU init here) */
    CHECK(n119 <= (unsigned)(dt / 0.004615 * 1.05) + 2);
    vcpu_set_control_nobank(MODE_SVC | PSR_IF);
}

TEST(irq_sync_only)
{
    setup_task();
    set_line(119, 2, IB(ib_handler), 8);
    W(CTL + 0) = 5;
    W(CTL + 4) = 0;
    htimer_t *wd = htimer_new("test-watchdog2", wd_cb, NULL);
    wd_fired = 0;
    htimer_mod_in(wd, 300000000ull);
    irq_stats_t s0 = irq_stats;
    g_opts.sync_irq_only = 1;
    start_sources(true, false);
    test_arm_fatal();
    uint32_t ret = hle_call_guest(HLE_SLOT_ADDR(NU_SLOT_SCHED), NULL, 0, SYSSTK);
    g_opts.sync_irq_only = 0;
    htimer_stop(wd);
    stop_sources();
    /* a task spinning in plain code never reaches a safe point: only the watchdog (host timer, run from the async
     * slot while no IRQ may be entered) ends it */
    CHECK_EQ(ret, 0xAB0);
    CHECK_EQ(wd_fired, 1);
    CHECK_EQ(irq_stats.taken_async - s0.taken_async, 0);
    CHECK_EQ(W(CNT + 4 * 119), 0);
    CHECK_EQ(irq_stats.async_with_i, 0);
    vcpu_set_control_nobank(MODE_SVC | PSR_IF);
}

TEST(irq_vtime_stm_rtc)
{
    /* vtime: WFI-style waits skip instead of sleeping */
    g_opts.vtime = 1;
    uint64_t v0 = host_now_ns(), r0 = now_ns();
    vcpu_wait_event(50000000ull);
    uint64_t v1 = host_now_ns(), r1 = now_ns();
    g_opts.vtime = 0;
    CHECK(v1 - v0 >= 50000000ull);
    CHECK(r1 - r0 < 40000000ull);
    /* STM: CLC 0x001A1A14 -> RMC 26 -> 1 MHz from fSTM 26 MHz */
    mmio_w(PMB8876_STM_BASE + STM_CLC, 0x001A1A14);
    uint32_t a = mmio_r(PMB8876_STM_BASE + STM_TIM0);
    usleep(20000);
    uint32_t b = mmio_r(PMB8876_STM_BASE + STM_TIM0);
    CHECK(b - a >= 19000 && b - a < 200000);
    CHECK_EQ(mmio_r(PMB8876_STM_BASE + STM_CAP), 0);
    /* RTC: unix seconds, running, 1 s T14 period with PRE */
    uint32_t cnt = mmio_r(PMB8876_RTC_BASE + RTC_CNT);
    CHECK((uint32_t)time(NULL) - cnt <= 2);
    CHECK(mmio_r(PMB8876_RTC_BASE + RTC_CON) & 1);
}
