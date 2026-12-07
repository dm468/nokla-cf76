/* tests/test_dsp_jit.c — Teak block JIT (src/dsplle/teak_jit_arm.h) against the interpreter: random states x random
 * instruction words / mask ROM windows (teak_jit_selftest).  EL71_JIT_ITERS=N for a longer run. */
#include <stdlib.h>
#include "test.h"

int teak_jit_selftest(unsigned iterations, uint32_t seed, int verbose);

TEST(dsp_jit_vs_interp)
{
    const char *n = getenv("EL71_JIT_ITERS");
    const char *sd = getenv("EL71_JIT_SEED");
    unsigned iters = n ? (unsigned)atoi(n) : 3000;
    CHECK_EQ(teak_jit_selftest(iters, sd ? (uint32_t)atoi(sd) : 12345, 1), 0);
}
