/* B-probe.c: what the Nokia 2780 (Cortex-A53, 32-bit Linux 4.9, ARMv7 user mode) does with the ARMv5
 * privileged / odd instructions found in EL71v45, and what a trap costs.
 * arm-linux-gnueabihf-gcc -O2 -static -marm -march=armv7-a -o B-probe B-probe.c
 * Each probe runs in a forked child; it reports "ok <value>", "SIGILL", "SIGSEGV", "SIGBUS", "SIGSYS" ... */
#define _GNU_SOURCE
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <errno.h>
#include <stdint.h>
#include <sys/wait.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <sys/mman.h>
#include <linux/seccomp.h>
#include <linux/filter.h>
#include <linux/audit.h>
#include <ucontext.h>
#include <stddef.h>

static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

typedef unsigned (*probe_fn)(void);

static void run(const char *name, probe_fn f)
{
    fflush(stdout);
    pid_t p = fork();
    if (p == 0) {
        alarm(2);
        unsigned v = f();
        printf("%-44s ok 0x%08x\n", name, v);
        fflush(stdout);
        _exit(0);
    }
    int st;
    waitpid(p, &st, 0);
    if (WIFSIGNALED(st))
        printf("%-44s %s\n", name, strsignal(WTERMSIG(st)));
    else if (WEXITSTATUS(st))
        printf("%-44s exit %d\n", name, WEXITSTATUS(st));
}

/* --- probes (ARM state) --- */
static unsigned p_mrs(void) { unsigned r; __asm__ volatile("mrs %0, cpsr" : "=r"(r)); return r; }
static unsigned p_msr_irqoff(void)
{   /* the TCT_Control_Interrupts pattern: does it trap, does the I bit stick? */
    unsigned r;
    __asm__ volatile("mrs r0, cpsr\n orr r0, r0, #0xc0\n msr cpsr_fsxc, r0\n mrs %0, cpsr" : "=r"(r) : : "r0", "cc");
    return r;
}
static unsigned p_msr_mode_sys(void)
{
    unsigned r;
    __asm__ volatile("mrs r0, cpsr\n orr r0, r0, #0x1f\n msr cpsr_c, r0\n mrs %0, cpsr" : "=r"(r) : : "r0", "cc");
    return r;
}
static unsigned p_mrs_spsr(void) { unsigned r; __asm__ volatile(".word 0xe14f0000\n mov %0, r0" : "=r"(r) : : "r0"); return r; }
static unsigned p_msr_spsr(void) { __asm__ volatile("mov r0, #0x10\n .word 0xe16ff000" : : : "r0"); return 0; }
static unsigned p_ldm_user(void)
{   /* ldm sp, {r0}^  (user-bank load, no pc) */
    unsigned r, buf[2] = {0x1234, 0};
    __asm__ volatile("mov r1, %1\n .word 0xe8d10001\n mov %0, r0" : "=r"(r) : "r"(buf) : "r0", "r1");
    return r;
}
static unsigned p_movs_pc_lr(void)
{   /* movs pc, lr: exception return from user mode */
    unsigned r = 0;
    __asm__ volatile("adr lr, 1f\n .word 0xe1b0f00e\n mov r0, r0\n1: mrs %0, cpsr" : "=r"(r) : : "lr", "cc");
    return r;
}
static unsigned p_mcr_dsb(void) { __asm__ volatile("mov r0, #0\n mcr p15, 0, r0, c7, c10, 4" : : : "r0"); return 0; }
static unsigned p_mcr_isb(void) { __asm__ volatile("mov r0, #0\n mcr p15, 0, r0, c7, c5, 4" : : : "r0"); return 0; }
static unsigned p_mcr_wfi926(void) { __asm__ volatile("mov r0, #0\n .word 0xee070f90" : : : "r0"); return 0; }
static unsigned p_mcr_dcache_mva(void) { unsigned x = 0; __asm__ volatile("mcr p15, 0, %0, c7, c10, 1" : : "r"(&x)); return 0; }
static unsigned p_mcr_icache_all(void) { __asm__ volatile("mov r0, #0\n mcr p15, 0, r0, c7, c5, 0" : : : "r0"); return 0; }
static unsigned p_mrc_sctlr(void) { unsigned r; __asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(r)); return r; }
static unsigned p_mrc_id(void) { unsigned r; __asm__ volatile("mrc p15, 0, %0, c0, c0, 0" : "=r"(r)); return r; }
static unsigned p_mrc_tpidruro(void) { unsigned r; __asm__ volatile("mrc p15, 0, %0, c13, c0, 3" : "=r"(r)); return r; }
static unsigned p_mrc_jidr(void) { unsigned r; __asm__ volatile(".word 0xeef00e10\n mov %0, r0" : "=r"(r) : : "r0"); return r; }
static unsigned p_mcr_jmcr(void) { __asm__ volatile("mov r0, #0\n .word 0xeee20e10" : : : "r0"); return 0; } /* mcr p14,7,r0,c2,c0,0 */
static unsigned p_mcr_joscr(void) { __asm__ volatile("mov r0, #0\n .word 0xeee10e10" : : : "r0"); return 0; } /* mcr p14,7,r0,c1,c0,0 */
static unsigned p_bxj(void)
{   /* bxj r1 with r1 -> label: trivial Jazelle = plain bx */
    unsigned r;
    __asm__ volatile("adr r1, 1f\n mov r0, #1\n .word 0xe12fff21\n mov r0, #2\n1: mov %0, r0" : "=r"(r) : : "r0", "r1");
    return r;
}
static unsigned p_swp(void)
{
    static unsigned w = 5;
    unsigned r;
    __asm__ volatile("mov r1, #7\n swp r0, r1, [%1]\n mov %0, r0" : "=r"(r) : "r"(&w) : "r0", "r1", "memory");
    return r * 16 + w;
}
static unsigned p_bkpt(void) { __asm__ volatile(".word 0xe1200070"); return 0; }
static unsigned p_udf(void) { __asm__ volatile(".word 0xe7f000f0"); return 0; }
static unsigned p_svc2_r7bad(void)
{   /* the firmware's SExit "svc 2" with whatever r7 holds: here r7 = 0xffff (no such syscall) */
    unsigned r;
    __asm__ volatile("push {r7}\n mov r7, #0xff00\n orr r7, r7, #0xff\n mov r0, #0\n svc #2\n mov %0, r0\n pop {r7}" : "=r"(r) : : "r0", "memory");
    return r;
}
static unsigned p_svc2_r7getpid(void)
{   /* same, r7 = __NR_getpid (20): the immediate is ignored by an EABI kernel */
    unsigned r;
    __asm__ volatile("push {r7}\n mov r7, #20\n svc #2\n mov %0, r0\n pop {r7}" : "=r"(r) : : "r0", "memory");
    return r;
}
static unsigned p_svc_oabi_cacheflush(void)
{   /* the Java VM's svc 0x9f0002 (OABI cacheflush) with r7 = 0xffff */
    unsigned r, buf[4];
    __asm__ volatile("push {r7}\n mov r7, #0xff00\n orr r7, r7, #0xff\n mov r0, %1\n add r1, r0, #16\n mov r2, #0\n"
                     ".word 0xef9f0002\n mov %0, r0\n pop {r7}" : "=r"(r) : "r"(buf) : "r0", "r1", "r2", "memory");
    return r;
}
static unsigned p_unaligned_ldr(void)
{
    static unsigned char b[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    unsigned r;
    __asm__ volatile("ldr %0, [%1]" : "=r"(r) : "r"(b + 1));
    return r; /* ARMv5 rotation would give 0x11444332 ; real unaligned 0x55443322 */
}
static unsigned p_unaligned_ldm(void)
{
    static unsigned char b[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    unsigned r;
    __asm__ volatile("ldm %1, {r0, r1}\n mov %0, r0" : "=r"(r) : "r"(b + 2) : "r0", "r1");
    return r;
}
static unsigned p_unaligned_ldrd(void)
{
    static unsigned char b[16] __attribute__((aligned(8))) = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    unsigned r;
    __asm__ volatile("ldrd r2, r3, [%1]\n mov %0, r2" : "=r"(r) : "r"(b + 4) : "r2", "r3");
    return r;
}
static unsigned p_map0(void)
{
    void *p = mmap((void *)0, 0x10000, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
    return p == MAP_FAILED ? (unsigned)-errno : (unsigned)(uintptr_t)p;
}
static unsigned p_mapF0(void)
{
    void *p = mmap((void *)0xF0000000, 0x1000, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
    return p == MAP_FAILED ? (unsigned)-errno : (unsigned)(uintptr_t)p;
}
static unsigned p_mapA0(void)
{
    void *p = mmap((void *)0xA0000000, 0x04000000, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0);
    return p == MAP_FAILED ? (unsigned)-errno : (unsigned)(uintptr_t)p;
}

/* --- trap cost --- */
static volatile unsigned long ntraps;
static void on_ill(int s, siginfo_t *si, void *uc_)
{
    ucontext_t *uc = uc_;
    uc->uc_mcontext.arm_pc += 4;
    ntraps++;
}
static void on_sys(int s, siginfo_t *si, void *uc_)
{
    ucontext_t *uc = uc_;
    uc->uc_mcontext.arm_r0 = 0;   /* pc already past the svc */
    ntraps++;
}
static __attribute__((noinline)) void hle_stub(volatile unsigned *v) { *v |= 0xc0; }

static void bench(void)
{
    struct sigaction sa = {0};
    sa.sa_sigaction = on_ill;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGILL, &sa, 0);
    const int N = 200000;
    double t = now();
    for (int i = 0; i < N; i++)
        __asm__ volatile(".word 0xe7f000f0" ::: "memory");
    t = now() - t;
    printf("%-44s %.3f us per trap (%lu traps)\n", "SIGILL udf trap+emulate round trip", t / N * 1e6, ntraps);

    volatile unsigned v = 0;
    t = now();
    for (int i = 0; i < 20000000; i++)
        hle_stub(&v);
    t = now() - t;
    printf("%-44s %.4f us per call\n", "HLE: bl to a plain C stub", t / 20000000 * 1e6);

    unsigned w = 0;
    t = now();
    for (int i = 0; i < 200000; i++)
        __asm__ volatile("mov r1, #1\n swp r0, r1, [%0]" : : "r"(&w) : "r0", "r1", "memory");
    t = now() - t;
    printf("%-44s %.3f us per swp\n", "SWP (kernel CONFIG_SWP_EMULATE)", t / 200000 * 1e6);

    t = now();
    for (int i = 0; i < 2000000; i++)
        __asm__ volatile("mrs r0, cpsr\n orr r0, r0, #0xc0\n msr cpsr_fsxc, r0" ::: "r0", "cc");
    t = now() - t;
    printf("%-44s %.4f us per pair (no trap: control bits ignored)\n", "mrs+msr cpsr in user mode", t / 2000000 * 1e6);

    /* seccomp: every syscall from a code range -> SIGSYS (here: all svc with r7=0xffff, i.e. "foreign") */
    pid_t p = fork();
    if (p == 0) {
        struct sigaction sb = {0};
        sb.sa_sigaction = on_sys;
        sb.sa_flags = SA_SIGINFO;
        sigaction(SIGSYS, &sb, 0);
        struct sock_filter f[] = {
            BPF_STMT(BPF_LD | BPF_W | BPF_ABS, offsetof(struct seccomp_data, nr)),
            BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, 0xffff, 0, 1),
            BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_TRAP),
            BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ALLOW),
        };
        struct sock_fprog prog = {sizeof f / sizeof f[0], f};
        if (prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) || prctl(PR_SET_SECCOMP, SECCOMP_MODE_FILTER, &prog)) {
            printf("seccomp: %s\n", strerror(errno));
            _exit(1);
        }
        ntraps = 0;
        double t2 = now();
        for (int i = 0; i < 100000; i++)
            __asm__ volatile("push {r7}\n mov r7, #0xff00\n orr r7, r7, #0xff\n svc #2\n pop {r7}" ::: "r0", "memory");
        t2 = now() - t2;
        printf("%-44s %.3f us per trap (%lu traps)\n", "seccomp RET_TRAP -> SIGSYS round trip", t2 / 100000 * 1e6, ntraps);
        t2 = now();
        for (int i = 0; i < 100000; i++)
            syscall(SYS_getppid);
        t2 = now() - t2;
        printf("%-44s %.3f us per call\n", "plain getppid syscall (seccomp on)", t2 / 100000 * 1e6);
        fflush(stdout);
        _exit(0);
    }
    waitpid(p, 0, 0);
}

int main(void)
{
    setvbuf(stdout, 0, _IOLBF, 0);
    run("mrs r0,cpsr", p_mrs);
    run("msr cpsr_fsxc (IRQ+FIQ off) then mrs", p_msr_irqoff);
    run("msr cpsr_c (mode -> SYS) then mrs", p_msr_mode_sys);
    run("mrs r0,spsr", p_mrs_spsr);
    run("msr spsr_fsxc,r0", p_msr_spsr);
    run("ldm r1,{r0}^ (user bank)", p_ldm_user);
    run("movs pc,lr (exception return)", p_movs_pc_lr);
    run("mcr p15 c7,c10,4 (drain WB / CP15DSB)", p_mcr_dsb);
    run("mcr p15 c7,c5,4 (CP15ISB)", p_mcr_isb);
    run("mcr p15 c7,c0,4 (ARM926 WFI)", p_mcr_wfi926);
    run("mcr p15 c7,c10,1 (D-cache clean MVA)", p_mcr_dcache_mva);
    run("mcr p15 c7,c5,0 (I-cache inv all)", p_mcr_icache_all);
    run("mrc p15 c1 (SCTLR)", p_mrc_sctlr);
    run("mrc p15 c0 (MIDR)", p_mrc_id);
    run("mrc p15 c13,c0,3 (TPIDRURO)", p_mrc_tpidruro);
    run("mrc p14,7,c0 (Jazelle JIDR)", p_mrc_jidr);
    run("mcr p14,7,c1 (Jazelle JOSCR)", p_mcr_joscr);
    run("mcr p14,7,c2 (Jazelle JMCR)", p_mcr_jmcr);
    run("bxj r1 (expect 1 = acted as bx)", p_bxj);
    run("swp (result*16+mem, expect 0x57)", p_swp);
    run("bkpt", p_bkpt);
    run("udf", p_udf);
    run("svc 2 with r7=0xffff (returns -ENOSYS?)", p_svc2_r7bad);
    run("svc 2 with r7=20 (getpid!)", p_svc2_r7getpid);
    run("svc 0x9f0002 (OABI cacheflush), r7=0xffff", p_svc_oabi_cacheflush);
    run("unaligned ldr (+1)", p_unaligned_ldr);
    run("unaligned ldm (+2)", p_unaligned_ldm);
    run("ldrd at 4-aligned", p_unaligned_ldrd);
    run("mmap fixed 0x0 (IRAM)", p_map0);
    run("mmap fixed 0xA0000000 64MB (flash)", p_mapA0);
    run("mmap fixed 0xF0000000 (MMIO)", p_mapF0);
    printf("getpid = %d\n", getpid());
    bench();
    return 0;
}
