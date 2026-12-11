/* log.c — logging, log_once set, exit hooks, guest state dump. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include "log.h"
#include "mem.h"

int log_level = LOG_INFO;
static FILE *log_f;
static struct timespec t_start;

void log_init(const char *path)
{
    clock_gettime(CLOCK_MONOTONIC, &t_start);
    log_f = stderr;
    if (path) {
        FILE *f = fopen(path, "w");
        if (!f) { perror(path); exit(1); }
        setvbuf(f, NULL, _IOLBF, 0);
        log_f = f;
    }
}

void log_vmsg(int lvl, const char *cat, const char *fmt, va_list ap)
{
    static const char lc[] = "EWIDT";
    if (lvl > log_level) return;
    if (!log_f) log_init(NULL);
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    double s = (t.tv_sec - t_start.tv_sec) + (t.tv_nsec - t_start.tv_nsec) * 1e-9;
    size_t n = strlen(fmt);
    bool nl = !n || fmt[n - 1] != '\n';
    if (lvl <= LOG_ERR && log_f != stderr) {      /* errors also visible on the console */
        va_list ap2;
        va_copy(ap2, ap);
        fprintf(stderr, "%9.4f E %-5s ", s, cat ? cat : "-");
        vfprintf(stderr, fmt, ap2);
        if (nl) fputc('\n', stderr);
        va_end(ap2);
    }
    fprintf(log_f, "%9.4f %c %-5s ", s, lc[lvl < 5 ? lvl : 4], cat ? cat : "-");
    vfprintf(log_f, fmt, ap);
    if (nl) fputc('\n', log_f);
}

void log_msg(int lvl, const char *cat, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    log_vmsg(lvl, cat, fmt, ap);
    va_end(ap);
}

void log_flush(void) { if (log_f) fflush(log_f); }

/* open-addressing set of 64-bit keys (0 key mapped to a sentinel) */
static uint64_t *once_tab;
static size_t once_cap, once_n;

static void once_insert(uint64_t k)
{
    size_t m = once_cap - 1, i = (size_t)((k * 0x9E3779B97F4A7C15ull) >> 32) & m;
    while (once_tab[i]) i = (i + 1) & m;
    once_tab[i] = k;
}

bool log_once(uint64_t key)
{
    if (!key) key = 0xFFFFFFFFFFFFFFFFull;
    if (once_n * 2 >= once_cap) {
        uint64_t *old = once_tab;
        size_t oc = once_cap;
        once_cap = oc ? oc * 2 : 4096;
        once_tab = calloc(once_cap, sizeof *once_tab);
        if (!once_tab) return false;
        for (size_t i = 0; i < oc; i++) if (old[i]) once_insert(old[i]);
        free(old);
    }
    size_t m = once_cap - 1, i = (size_t)((key * 0x9E3779B97F4A7C15ull) >> 32) & m;
    while (once_tab[i]) {
        if (once_tab[i] == key) return false;
        i = (i + 1) & m;
    }
    once_tab[i] = key;
    once_n++;
    return true;
}

/* ---- exit hooks ---- */
static void (*hooks[32])(void);
static int nhooks, hooks_ran;

void at_exit_hook(void (*fn)(void)) { if (nhooks < (int)ARRAY_SIZE(hooks)) hooks[nhooks++] = fn; }

void run_exit_hooks(void)
{
    if (hooks_ran++) return;
    for (int i = nhooks - 1; i >= 0; i--) hooks[i]();
    log_flush();
}

void runner_exit(int code)
{
    run_exit_hooks();
    fflush(stdout);
    fflush(stderr);
    _exit(code);
}

void (*die_hook)(const char *msg);

void die(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    char msg[200];
    va_list ap2;
    va_copy(ap2, ap);
    vsnprintf(msg, sizeof msg, fmt, ap2);
    va_end(ap2);
    log_vmsg(LOG_ERR, "FATAL", fmt, ap);
    va_end(ap);
    if (die_hook) die_hook(msg);      /* crash.c: crash screen (thread F, guest started); returns if not taken */
    runner_exit(2);
}

/* ---- guest state ---- */
#define NU_CURRENT_THREAD 0xA8D95BCCu   /* TCD_Current_Thread (D §1.1) */

void log_guest_state(int lvl, const char *cat, const cpu_regs_t *r)
{
    const uint32_t *g = r->r;
    log_msg(lvl, cat, " r0=%08x  r1=%08x  r2=%08x  r3=%08x  r4=%08x  r5=%08x  r6=%08x  r7=%08x",
            g[0], g[1], g[2], g[3], g[4], g[5], g[6], g[7]);
    log_msg(lvl, cat, " r8=%08x  r9=%08x r10=%08x r11=%08x r12=%08x  sp=%08x  lr=%08x  pc=%08x cpsr=%08x%s",
            g[8], g[9], g[10], g[11], g[12], g[13], g[14], g[15], r->cpsr, (r->cpsr & CPSR_T) ? " T" : "");
    uint32_t sp = g[13] & ~3u;
    for (int row = 0; row < 8; row++) {
        char line[128];
        int n = snprintf(line, sizeof line, " [sp+%02x]", row * 32);
        for (int i = 0; i < 8; i++) {
            uint32_t a = sp + row * 32 + i * 4;
            if (mem_readable(a, 4)) n += snprintf(line + n, sizeof line - n, " %08x", *(volatile uint32_t *)(uintptr_t)a);
            else n += snprintf(line + n, sizeof line - n, " --------");
        }
        log_msg(lvl, cat, "%s", line);
    }
    if (mem_readable(NU_CURRENT_THREAD, 4)) {
        uint32_t tcb = *(volatile uint32_t *)NU_CURRENT_THREAD;
        char name[9] = "";
        if (tcb && mem_readable(tcb + 0x10, 8)) {
            memcpy(name, (void *)(uintptr_t)(tcb + 0x10), 8);
            for (int i = 0; i < 8; i++) if (name[i] && (name[i] < 32 || name[i] > 126)) name[i] = '?';
        }
        log_msg(lvl, cat, " current thread tcb=%08x name='%s'", tcb, name);
    }
}

el71_opts_t g_opts = { .entry = GUEST_ENTRY, .top_n = 50 };
