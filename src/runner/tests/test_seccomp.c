/* test_seccomp.c — M2-T1: the --seccomp safety net (trap_install_seccomp) turns an svc executed from a guest
 * range into a "missed svc" stop.  Under qemu-arm seccomp is ENOSYS -> the test only checks that the call fails
 * cleanly; on the phone (`el71test seccomp`) it installs the filter (irreversible, so it runs last by name order
 * only if selected; other tests never execute svc from guest ranges, so it is harmless in a full run too). */
#include <string.h>
#include <unistd.h>
#include <sys/syscall.h>
#include "test.h"
#include "trap.h"
#include "hle.h"

static const uint32_t blob_svc[] = {
    0xE3A07014,   /* mov r7, #20 (getpid) */
    0xEF000000,   /* svc 0 */
    0xE3A00005,   /* mov r0, #5 */
    0xE12FFF1E,   /* bx lr */
};

TEST(seccomp)
{
    if (trap_install_seccomp()) { printf("  seccomp not available here (qemu-arm?): skipped\n"); return; }
    CHECK(syscall(SYS_getpid) > 0);              /* host syscalls (runner text, vdso) still allowed */
    const uint32_t at = 0xA8200000u;
    guest_load_blob(at, blob_svc, blob_svc + 4);
    unsigned n0 = trap_sys_count;
    test_arm_fatal();
    CHECK_EQ(hle_call_guest(at, NULL, 0, 0xA8201000u), TEST_FATAL_RET);
    CHECK_EQ(test_fatal_count, 1);
    CHECK_EQ(trap_sys_count, n0 + 1);
    CHECK(strstr(test_fatal_what, "missed svc @a8200004") != NULL);
    CHECK(getppid() > 0);
}
