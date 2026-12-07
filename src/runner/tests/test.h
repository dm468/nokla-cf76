/* tests/test.h — tiny unit-test harness for el71test (runs under qemu-arm: `make test`, `make test TESTS=name`).
 * Add a file tests/test_foo.c:
 *     #include "test.h"
 *     TEST(foo_basic) { CHECK_EQ(1 + 1, 2); }
 * The core environment (log, traps, memory without image, HLE slots, devices) is set up once by test_main.c.
 * Guest code for tests: write position-independent ARMv5 code in a tests/ .S blob, copy it into SDRAM with
 * guest_load_blob() and call it with hle_call_guest() (see test_core.c). */
#pragma once
#include <stdio.h>
#include "el71.h"

typedef struct el71_test {
    const char *name;
    void (*fn)(void);
} el71_test_t;

#define TEST(n)                                                                                                \
    static void test_##n(void);                                                                                \
    static const el71_test_t el71_test_##n __attribute__((used, section("el71_test"), aligned(4))) = { #n, test_##n }; \
    static void test_##n(void)

extern int test_failures, test_checks;

#define CHECK(c) do { test_checks++; if (!(c)) { test_failures++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { unsigned long long a_ = (unsigned long long)(a), b_ = (unsigned long long)(b); test_checks++; \
    if (a_ != b_) { test_failures++; printf("  FAIL %s:%d: %s == %s: 0x%llx != 0x%llx\n", __FILE__, __LINE__, #a, #b, a_, b_); } } while (0)

/* copy [start,end) host bytes to guest address dst (must be mapped RWX), flush icache */
void guest_load_blob(uint32_t dst, const void *start, const void *end);

/* fatal-stop capture: while armed, guest_fatal() redirects the guest back to the host (hle_call_guest returns
 * TEST_FATAL_RET) and counts the stop */
#define TEST_FATAL_RET 0xDEADDEADu
extern int test_fatal_count;
extern char test_fatal_what[256];
void test_arm_fatal(void);
