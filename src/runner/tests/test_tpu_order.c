/* tests/test_tpu_order.c — GSM L1 frame interrupts in order (2026-12-09): with INT0 (frame) and INT1 (in-frame)
 * both running, every frame must reach the guest as INT0 -> frame code (L1 slot set) -> INT1 -> next INT0, also
 * when thread F stalls 0.5 s and the TPU catches up; no frame lost, no slot set twice. Host-side guest model. */
#define _GNU_SOURCE
#include <string.h>
#include <time.h>
#include "test.h"
#include "dev.h"
#include "timers.h"
#include "cpu_regs.h"

static void mw(uint32_t a, uint32_t v) { const mmio_region_t *m = mmio_find(a); if (m) m->ops->write(m->opaque, a - m->base, v, 4); }
static uint32_t mr(uint32_t a) { const mmio_region_t *m = mmio_find(a); return m ? m->ops->read(m->opaque, a - m->base, 4) : 0; }
static uint64_t ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000000ull + t.tv_nsec; }

extern void tpu_l1_slot_set(void);
extern void tpu_irq_entry(int n);
extern void tpu_order_stats(uint64_t *waited, uint64_t *timeouts, uint64_t *resyncs);

TEST(tpu_frames_in_order_after_stall)
{
    uint32_t b = PMB8876_TPU_BASE;
    mw(b + TPU_CLC, 0x100);
    mw(b + TPU_GSMCLK1, 1);
    mw(b + TPU_GSMCLK2, 4);
    mw(b + TPU_GSMCLK3, 2);
    mw(b + TPU_OVERFLOW, 0x270F);
    mw(b + TPU_INT0, 0);
    mw(b + TPU_INT1, 9000);
    mw(b + TPU_SRC0, MOD_SRC_CLRR | MOD_SRC_SRE);
    mw(b + TPU_SRC1, MOD_SRC_CLRR | MOD_SRC_SRE);
    mw(b + TPU_PARAM, 3);
    unsigned n0 = 0, n1 = 0, twice = 0, both = 0, order = 0, last = 1;
    bool slot = false, stalled = false;
    uint64_t t0 = ns(), stall_end = 0, frame_code_at = 0;
    while (ns() - t0 < 3000000000ull) {
        timers_run_due();
        uint64_t now = ns();
        if (!stalled && now - t0 > 1000000000ull) {           /* thread F stalls 0.5 s */
            struct timespec ts = { 0, 500000000L };
            nanosleep(&ts, NULL);
            stalled = true;
            stall_end = ns();
            continue;
        }
        if (frame_code_at && now >= frame_code_at) {          /* the frame HISR (runs a little after the tick) */
            frame_code_at = 0;
            if (slot) twice++;
            slot = true;
            tpu_l1_slot_set();
        }
        bool r0 = mr(b + TPU_SRC0) & MOD_SRC_SRR, r1 = mr(b + TPU_SRC1) & MOD_SRC_SRR;
        if (r0 && r1) both++;
        if (r0) {
            if (last != 1) order++;
            last = 0; n0++;
            tpu_irq_entry(PMB8876_TPU_INT0_IRQ);
            mw(b + TPU_SRC0, MOD_SRC_CLRR | MOD_SRC_SRE);
            frame_code_at = ns() + 200000;                    /* 0.2 ms later */
        } else if (r1) {
            if (last != 0) order++;
            last = 1; n1++;
            tpu_irq_entry(PMB8876_TPU_INT1_IRQ);
            slot = false;                                     /* INT1 runs the slot's action */
            mw(b + TPU_SRC1, MOD_SRC_CLRR | MOD_SRC_SRE);
        }
    }
    double frame = (double)(ns() - t0) / 1e9;
    uint64_t waited, timeouts, resyncs;
    tpu_order_stats(&waited, &timeouts, &resyncs);
    printf("  %u INT0, %u INT1 in %.2f s (stall 0.5 s at 1 s, caught up %s); slot set twice %u, out of order %u, both "
           "pending %u; INT1 waited %llu, timed out %llu, resyncs %llu\n", n0, n1, frame, stall_end ? "" : "?", twice, order,
           both, (unsigned long long)waited, (unsigned long long)timeouts, (unsigned long long)resyncs);
    mw(b + TPU_PARAM, 0);
    mw(b + TPU_SRC0, MOD_SRC_CLRR);
    mw(b + TPU_SRC1, MOD_SRC_CLRR);
    CHECK_EQ(twice, 0);
    CHECK_EQ(order, 0);
    CHECK_EQ(both, 0);
    CHECK(n0 >= n1 && n0 - n1 <= 1);
    /* nothing lost: the frames of all 3 s arrived (frame 9.23 ms at the tests' 26 MHz fSYS) */
    CHECK(n0 + 4 >= (unsigned)(frame / 0.009231));
}
