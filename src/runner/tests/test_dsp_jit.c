/* tests/test_dsp_jit.c — Teak block JIT (src/dsplle/teak_jit_arm.h) against the interpreter: random states x random
 * instruction words / mask ROM windows (teak_jit_selftest).  EL71_JIT_ITERS=N for a longer run. */
#include <stdio.h>
#include <stdlib.h>
#include "test.h"

int teak_jit_selftest(unsigned iterations, uint32_t seed, int verbose);
void teak_kernels_report(void (*out)(const char *line));
static void kline(const char *l) { fprintf(stderr, "  %s\n", l); }

TEST(dsp_jit_vs_interp)
{
    const char *n = getenv("EL71_JIT_ITERS");
    const char *sd = getenv("EL71_JIT_SEED");
    unsigned iters = n ? (unsigned)atoi(n) : 3000;
    setenv("EL71_DSP_KERNELS", "1", 0);     /* the C kernels (off by default in the runner) are tested too */
    CHECK_EQ(teak_jit_selftest(iters, sd ? (uint32_t)atoi(sd) : 12345, 1), 0);
    teak_kernels_report(kline);
}

void teak_kernel_dump(uint32_t key, unsigned n);

/* EL71_KDUMP=key,n (key = bank << 16 | address): print decoded mask ROM instructions as kernel table rows */
TEST(dsp_kernel_dump)
{
    const char *d = getenv("EL71_KDUMP");
    if (d) {
        unsigned key = 0, n = 0;
        if (sscanf(d, "%x,%u", &key, &n) == 2) teak_kernel_dump(key, n);
    }
    CHECK_EQ(0, 0);
}

void teak_kernel_bench(void);

/* EL71_KBENCH=1: kernels on/off speed on the mask ROM subroutines (meaningful on the phone, not under qemu) */
TEST(dsp_kernel_bench)
{
    if (getenv("EL71_KBENCH")) { setenv("EL71_DSP_KERNELS", "1", 0); teak_kernel_bench(); }
    CHECK_EQ(0, 0);
}
