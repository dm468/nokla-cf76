/* prof.c — --prof[=HZ]: statistical CPU profiler (M2-T2).  ITIMER_PROF (process CPU time, user+sys) sends
 * SIGPROF to the thread that is running; the handler counts the interrupted pc: guest code (firmware) or host
 * (runner text; kernel time shows up at the user pc where it was spent: syscall sites, signal returns).  At exit
 * the top PCs are logged ("prof" lines; host PCs: `arm-linux-gnueabihf-addr2line -fe runner/el71run PC`).
 * --prof=HZ:START discards the samples taken before START seconds (profile the idle phase only).
 * Thread H blocks every signal, so its CPU time is not sampled (it shows only in the monitor's totals). */
#define _GNU_SOURCE
#include <signal.h>
#include <pthread.h>
#include <string.h>
#include <stdlib.h>
#include <sys/time.h>
#include <ucontext.h>
#include "el71.h"
#include "log.h"
#include "prof.h"
#include "timers.h"

#define PBITS 13
#define PSIZE (1u << PBITS)
static struct { uint32_t pc, n; } tab[PSIZE];
static volatile uint32_t n_guest, n_host, n_dropped;
static struct { uint32_t pc, n; } ltab[PSIZE];   /* EL71_PROF_LR=1: guest samples by lr (call sites of leaf code) */
static int lr_on;
/* EL71_PROF_SNAP=LO:HI (hex guest pcs): keep up to 8 register + stack snapshots of samples with LO <= pc < HI (>= 0.5 s
 * apart, after the --prof start time), logged at exit -- arguments of a guest function that spins */
#define SNAP_N 8
#define SNAP_W 96
static uint32_t snap_lo, snap_hi, snap_n, snap_ticks;
static volatile int snap_armed;
static struct { uint32_t r[16], cpsr, st[SNAP_W]; } snaps[SNAP_N];

static void on_prof(int sig, siginfo_t *si, void *ctx)
{
    (void)sig; (void)si;
    uint32_t pc = ((ucontext_t *)ctx)->uc_mcontext.arm_pc;
    if (host_pc(pc)) n_host++;
    else {
        n_guest++;
        if (snap_armed && pc >= snap_lo && pc < snap_hi && snap_n < SNAP_N && ++snap_ticks >= 500) {
            const uint32_t *g = (const uint32_t *)&((ucontext_t *)ctx)->uc_mcontext.arm_r0;
            snap_ticks = 0;
            for (int i = 0; i < 16; i++) snaps[snap_n].r[i] = g[i];
            snaps[snap_n].cpsr = g[16];
            const volatile uint32_t *sp = (const volatile uint32_t *)(uintptr_t)(g[13] & ~3u);
            for (int i = 0; i < SNAP_W; i++) snaps[snap_n].st[i] = sp[i];
            snap_n++;
        }
        if (lr_on) {
            uint32_t lr = ((ucontext_t *)ctx)->uc_mcontext.arm_lr;
            uint32_t g = (lr * 2654435761u) >> (32 - PBITS);
            for (unsigned i = 0; i < 32; i++, g = (g + 1) & (PSIZE - 1)) {
                if (!ltab[g].n) { ltab[g].pc = lr; ltab[g].n = 1; break; }
                if (ltab[g].pc == lr) { ltab[g].n++; break; }
            }
        }
    }
    uint32_t h = (pc * 2654435761u) >> (32 - PBITS);
    for (unsigned i = 0; i < 32; i++, h = (h + 1) & (PSIZE - 1)) {
        if (!tab[h].n) { tab[h].pc = pc; tab[h].n = 1; return; }
        if (tab[h].pc == pc) { tab[h].n++; return; }
    }
    n_dropped++;
}

static void prof_dump(void)
{
    struct itimerval off;
    memset(&off, 0, sizeof off);
    setitimer(ITIMER_PROF, &off, NULL);
    uint32_t tot = n_guest + n_host;
    for (uint32_t k = 0; k < snap_n; k++) {
        const uint32_t *r = snaps[k].r;
        LOGI("prof", "snap %u: r0-r7 %08x %08x %08x %08x %08x %08x %08x %08x", k, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
        LOGI("prof", "snap %u: r8-pc %08x %08x %08x %08x %08x sp=%08x lr=%08x pc=%08x cpsr=%08x", k, r[8], r[9], r[10], r[11],
             r[12], r[13], r[14], r[15], snaps[k].cpsr);
        for (int i = 0; i < SNAP_W; i += 8)
            LOGI("prof", "snap %u: [sp+%03x] %08x %08x %08x %08x %08x %08x %08x %08x", k, 4 * i, snaps[k].st[i], snaps[k].st[i + 1],
                 snaps[k].st[i + 2], snaps[k].st[i + 3], snaps[k].st[i + 4], snaps[k].st[i + 5], snaps[k].st[i + 6], snaps[k].st[i + 7]);
    }
    if (!tot) return;
    LOGI("prof", "%u samples: guest %.1f %%, host %.1f %% (dropped %u)", tot, 100.0 * n_guest / tot,
         100.0 * n_host / tot, n_dropped);
    static uint32_t idx[PSIZE];
    unsigned m = 0;
    for (unsigned i = 0; i < PSIZE; i++) if (tab[i].n) idx[m++] = i;
    const char *te = getenv("EL71_PROF_TOP");     /* number of PCs to log (default 120) */
    unsigned top = te ? (unsigned)atoi(te) : 120;
    if (lr_on) {
        unsigned ml = 0;
        static uint32_t li[PSIZE];
        for (unsigned i = 0; i < PSIZE; i++) if (ltab[i].n) li[ml++] = i;
        for (unsigned t = 0; t < 200 && t < ml; t++) {
            unsigned b = t;
            for (unsigned j = t + 1; j < ml; j++) if (ltab[li[j]].n > ltab[li[b]].n) b = j;
            uint32_t x = li[b]; li[b] = li[t]; li[t] = x;
            LOGI("prof", "lr    %08x %6u", ltab[x].pc, ltab[x].n);
        }
    }
    for (unsigned t = 0; t < top && t < m; t++) {
        unsigned b = t;
        for (unsigned j = t + 1; j < m; j++) if (tab[idx[j]].n > tab[idx[b]].n) b = j;
        uint32_t x = idx[b]; idx[b] = idx[t]; idx[t] = x;
        LOGI("prof", "%-5s %08x %6u %5.1f %%", host_pc(tab[x].pc) ? "host" : "guest", tab[x].pc, tab[x].n,
             100.0 * tab[x].n / tot);
    }
}

static void prof_reset(void *o)
{
    (void)o;
    sigset_t s, old;
    sigemptyset(&s);
    sigaddset(&s, SIGPROF);
    pthread_sigmask(SIG_BLOCK, &s, &old);
    memset(tab, 0, sizeof tab);
    memset(ltab, 0, sizeof ltab);
    snap_armed = snap_hi != 0;
    n_guest = n_host = n_dropped = 0;
    pthread_sigmask(SIG_SETMASK, &old, NULL);
    LOGI("prof", "samples reset");
}

void prof_start(unsigned hz, unsigned start_s)
{
    if (!hz) hz = 997;
    lr_on = getenv("EL71_PROF_LR") != NULL;
    const char *sn = getenv("EL71_PROF_SNAP");
    if (sn) {
        char *e;
        snap_lo = (uint32_t)strtoul(sn, &e, 16);
        if (*e == ':') snap_hi = (uint32_t)strtoul(e + 1, NULL, 16);
        snap_armed = !start_s && snap_hi != 0;
    }
    if (start_s) htimer_mod_in(htimer_new("prof-reset", prof_reset, NULL), (uint64_t)start_s * 1000000000ull);
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = on_prof;
    sa.sa_flags = SA_SIGINFO | SA_ONSTACK | SA_RESTART;
    sigfillset(&sa.sa_mask);
    sigaction(SIGPROF, &sa, NULL);
    struct itimerval it = { { 0, (long)(1000000 / hz) }, { 0, (long)(1000000 / hz) } };
    setitimer(ITIMER_PROF, &it, NULL);
    at_exit_hook(prof_dump);
    LOGI("prof", "sampling CPU time at %u Hz", hz);
}
