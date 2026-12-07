/* dev/stm.c — System Timer F4B00000 (56-bit free-running counter, no IRQ) + HLE of its hot firmware readers.
 * M1-T5 (DESIGN §4.6, C §6).  Port of pmb887x-emu stm.c (GPL-2.0): counter = fSTM / RMC from host_now_ns();
 * the firmware sets CLC = 0x001A1A14 (RMC 26) -> 1 MHz.  TIMn = capture >> (0,4,..,20) / >> 32, CAP = high bits of
 * the last capture.
 * HLE (patches/hle.tsv, generic stubs on the host stack):
 *   A12DFE74 stm_time64   -> r0:r1 = 64-bit counter (TIM0 + CAP)
 *   A12DFE9C stm_now      -> r0 = TIM0
 *   A12DFEA8 stm_elapsed  -> r0 = TIM0 - r0
 *   A12DFEB8 stm_delay_us -> busy-wait r0 counter ticks: the host sleeps instead of spinning on MMIO traps. */
#define _GNU_SOURCE
#include <time.h>
#include <errno.h>
#include "dev.h"
#include "log.h"
#include "timers.h"
#include "hle.h"
#include "vcpu.h"
#include "decode.h"
#include "pmb_mod.h"
#include "sysregs.h"

static struct {
    pmod_clc_t clc;
    bool enabled;
    uint32_t freq;
    uint64_t start, counter, capture;
    uint64_t delays, delay_ticks;
} stm;

static uint64_t muldiv_ns(uint64_t ns, uint32_t hz)   /* ns * hz / 1e9 without overflow */
{
    return (ns / 1000000000u) * hz + (ns % 1000000000u) * hz / 1000000000u;
}

static uint64_t stm_now_ticks(void)
{
    if (!stm.enabled) return stm.counter;
    return stm.counter + muldiv_ns(host_now_ns() - stm.start, stm.freq);
}

static void stm_update(void)
{
    uint32_t rmc = pmod_clc_rmc(&stm.clc);
    uint32_t f = rmc ? cgu_fstm() / rmc : 0;
    bool en = f && pmod_clc_enabled(&stm.clc);
    if (en == stm.enabled && f == stm.freq) return;
    stm.counter = stm_now_ticks();
    stm.freq = f;
    stm.enabled = en;
    stm.start = host_now_ns();
    LOGD("stm", "fSTM %u / RMC %u = %u Hz %s", cgu_fstm(), rmc, f, en ? "ON" : "OFF");
}

uint64_t stm_ticks(void) { stm_update(); return stm_now_ticks() & 0x00FFFFFFFFFFFFFFull; }

static uint32_t stm_read(void *o, uint32_t off, unsigned size)
{
    stm_update();
    uint32_t v = 0, a = off & ~3u;
    switch (a) {
    case STM_CLC: v = pmod_clc_get(&stm.clc); break;
    case STM_ID: v = 0x0000C000; break;
    case STM_TIM0: case STM_TIM1: case STM_TIM2: case STM_TIM3: case STM_TIM4: case STM_TIM5:
        stm.capture = stm_ticks();
        v = (uint32_t)(stm.capture >> ((a - STM_TIM0) / 4 * 4));
        break;
    case STM_TIM6: stm.capture = stm_ticks(); v = (uint32_t)(stm.capture >> 32) & 0xFFFFFF; break;
    case STM_CAP: v = (uint32_t)(stm.capture >> 32) & 0xFFFFFF; break;
    default:
        if (log_once(0x5354000000000000ull | a)) LOGW("stm", "read unknown +%02x pc=%08x", a, bus_cur_pc);
    }
    return pmod_rd_sub(v, off, size);
}

static void stm_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    if ((off & ~3u) == STM_CLC) {
        pmod_clc_set(&stm.clc, pmod_wr_sub(pmod_clc_get(&stm.clc), off, val, size));
        stm_update();
    } else if (log_once(0x5354100000000000ull | off)) LOGW("stm", "write unknown +%02x <- %08x pc=%08x", off, val, bus_cur_pc);
}

static const mmio_ops_t stm_ops = { stm_read, stm_write };

/* ---------------- HLE ---------------- */
static void hle_stm_time64(cpu_regs_t *r)
{
    stm.capture = stm_ticks();
    r->r[0] = (uint32_t)stm.capture;
    r->r[1] = (uint32_t)(stm.capture >> 32) & 0xFFFFFF;
}
static void hle_stm_now(cpu_regs_t *r) { stm.capture = stm_ticks(); r->r[0] = (uint32_t)stm.capture; }
static void hle_stm_elapsed(cpu_regs_t *r) { stm.capture = stm_ticks(); r->r[0] = (uint32_t)stm.capture - r->r[0]; }
static void hle_stm_delay(cpu_regs_t *r)
{
    uint32_t n = r->r[0];
    stm.delays++;
    stm.delay_ticks += n;
    if (!n || !stm.enabled || !stm.freq) return;
    uint64_t ns = (uint64_t)n * 1000000000u / stm.freq;
    if (g_opts.vtime) {
        uint64_t end = host_now_ns() + ns;          /* virtual time moves with CPU time: just spin */
        while (host_now_ns() < end) { }
    } else {
        struct timespec ts = { (time_t)(ns / 1000000000u), (long)(ns % 1000000000u) };
        while (clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, &ts) == EINTR) { }
    }
    timers_run_due();
    vcpu_safe_point(r);
}
HLE_STUB("stm_time64", hle_stm_time64, 0);
HLE_STUB("stm_now", hle_stm_now, 0);
HLE_STUB("stm_elapsed", hle_stm_elapsed, 0);
HLE_STUB("stm_delay_us", hle_stm_delay, 0);

static void stm_reset(void)
{
    pmod_clc_init(&stm.clc);
    stm.enabled = false;
    stm.freq = 0;
    stm.counter = stm.capture = 0;
    stm_update();
}

static int stm_init(void)
{
    stm_reset();
    return mmio_map(PMB8876_STM_BASE, 0x100, &stm_ops, NULL, "stm");
}

static void stm_fini(void)
{
    if (stm.delays) LOGI("stm", "delay calls %llu (%llu ticks)", (unsigned long long)stm.delays, (unsigned long long)stm.delay_ticks);
}

EL71_DEVICE(stm, .init = stm_init, .reset = stm_reset, .fini = stm_fini, .prio = 40);
