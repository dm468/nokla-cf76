/* tests/test_main.c — el71test: core environment + run all TEST()s (or those named on the command line). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "test.h"
#include "log.h"
#include "mem.h"
#include "trap.h"
#include "hle.h"
#include "dev.h"

int test_failures, test_checks, test_fatal_count;
char test_fatal_what[256];

extern const el71_test_t __start_el71_test[], __stop_el71_test[];

void guest_load_blob(uint32_t dst, const void *start, const void *end)
{
    memcpy((void *)(uintptr_t)dst, start, (const char *)end - (const char *)start);
    __builtin___clear_cache((char *)(uintptr_t)dst, (char *)(uintptr_t)dst + ((const char *)end - (const char *)start));
}

static void fatal_hook(cpu_regs_t *r, const char *what)
{
    test_fatal_count++;
    snprintf(test_fatal_what, sizeof test_fatal_what, "%s", what);
    r->r[0] = TEST_FATAL_RET;
    r->r[15] = HLE_SLOT_ADDR(HLE_SLOT_RET_HOST);
    r->cpsr &= ~CPSR_T;
}

void test_arm_fatal(void)
{
    test_fatal_count = 0;
    test_fatal_what[0] = 0;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    log_level = getenv("EL71_TEST_VERBOSE") ? LOG_TRACE : LOG_WARN;
    log_init(NULL);
    trap_init();
    mem_init(NULL);
    hle_init();
    dev_init_all();
    trap_fatal_hook = fatal_hook;

    int ran = 0, failed_tests = 0;
    for (const el71_test_t *t = __start_el71_test; t < __stop_el71_test; t++) {
        if (argc > 1) {
            bool want = false;
            for (int i = 1; i < argc; i++) if (strstr(t->name, argv[i])) want = true;
            if (!want) continue;
        }
        int f0 = test_failures, c0 = test_checks;
        t->fn();
        ran++;
        bool ok = test_failures == f0;
        if (!ok) failed_tests++;
        printf("%s %-32s (%d checks)\n", ok ? "PASS" : "FAIL", t->name, test_checks - c0);
    }
    printf("%d tests, %d failed, %d checks, %d failed checks\n", ran, failed_tests, test_checks, test_failures);
    pc_counters_dump(10);
    return test_failures ? 1 : 0;
}
