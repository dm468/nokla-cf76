/* tests/test_exthp.c — ELF heap (dev/exthp.c) through the swilib entry points (exthp_swi).
 * The heap is set up once at start from the environment, so this runs only with it on:
 *   EL71_EXTHEAP_MB=1 EL71_EXTHEAP_MAX_MB=64 make test TESTS=exthp_big      (big mode, default)
 *   EL71_EXTHEAP_MB=8 EL71_EXTHEAP_MODE=windows make test TESTS=exthp_big  (old windows)
 *   EL71_EXTHEAP_MB=1 EL71_EXTHEAP_RESERVE_MB=$((MemAvailable_MB - 150)) ...  (limit by real memory, ~150 MB)
 * Without EL71_EXTHEAP_MB the test only checks that the heap is off. */
#include <stdlib.h>
#include <string.h>
#include "test.h"
#include "cpu_regs.h"
#include "exthp.h"

#define RAM_LR 0xA8000100u                         /* caller in RAM = an ELF */
static uint32_t lib(uint32_t num, uint32_t a0, uint32_t a1)
{
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = a0;
    r.r[1] = a1;
    r.r[14] = RAM_LR;
    if (!exthp_swi(&r, num, RAM_LR, false)) return 0xFFFFFFFFu;   /* not served here (firmware) */
    return r.r[0];
}

TEST(exthp_big)
{
    if (!exthp_size) { CHECK_EQ(exthp_free(), 0); printf("  (heap off: run with EL71_EXTHEAP_MB=1, see the file)\n"); return; }
    const char *m = getenv("EL71_EXTHEAP_MODE");
    bool big = !(m && !strcmp(m, "windows"));
    uint32_t f0 = lib(0x5F, 0, 0);
    CHECK(f0 > (1u << 20));
    /* many 1 MB blocks until the limit; each aligned, owned, filled */
    static uint32_t blk[600];
    int n = 0;
    while (n < 600) {
        uint32_t p = lib(0x14, 1u << 20, 0);
        if (!p) break;
        CHECK_EQ(p & 15, 0);
        CHECK(exthp_owns(p) && exthp_owns(p + (1u << 20) - 1));
        if (big) CHECK(p >= 0x80100000u && p < 0xA0000000u);
        memset((void *)(uintptr_t)p, n & 0xFF, 1u << 20);
        blk[n++] = p;
    }
    CHECK(n > 2);
    uint32_t fl = lib(0x5F, 0, 0);
    CHECK(fl < (3u << 20));                        /* honest: about nothing left (total, may be split over 2 arenas) */
    for (int i = 0; i < n; i++) {                  /* nothing overlapped */
        const uint8_t *q = (const uint8_t *)(uintptr_t)blk[i];
        CHECK(q[0] == (i & 0xFF) && q[(1u << 20) - 1] == (i & 0xFF));
    }
    /* realloc grows (copy), shrinks in place; calloc zeroes; mfree of a non-heap pointer goes to the firmware */
    lib(0x15, blk[--n], 0);
    uint32_t s = lib(0x14, 100, 0);
    memcpy((void *)(uintptr_t)s, "hello", 6);
    uint32_t s2 = lib(0xBA, s, 4000);
    CHECK(s2 && !strcmp((const char *)(uintptr_t)s2, "hello"));
    CHECK_EQ(lib(0xBA, s2, 10), s2);
    uint32_t c = lib(0x92, 10, 100);
    CHECK(c && ((const uint8_t *)(uintptr_t)c)[999] == 0);
    CHECK_EQ(lib(0x15, 0xA8001000u, 0), 0xFFFFFFFFu);
    lib(0x15, s2, 0);
    lib(0x15, c, 0);
    for (int i = 0; i < n; i++) lib(0x15, blk[i], 0);
    uint32_t f1 = lib(0x5F, 0, 0);
    if (!getenv("EL71_EXTHEAP_RESERVE_MB"))                /* with a real-memory budget the host's MemAvailable moves */
        CHECK(f1 + (2u << 20) > f0 && f1 < f0 + (2u << 20));   /* back to about the start */
    if (big) {                                     /* one big block after the frees: arenas coalesced */
        uint32_t b = lib(0x14, f1 > (40u << 20) ? 40u << 20 : f1 / 2, 0);
        CHECK(b != 0);
        lib(0x15, b, 0);
    }
    printf("  %s: %d x 1 MB, GetFreeRamAvail %u kB -> %u kB -> %u kB\n", big ? "big" : "windows", n + 1, f0 >> 10,
           fl >> 10, f1 >> 10);
}
