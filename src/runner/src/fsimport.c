/* fsimport.c — `--import HOSTDIR=FWDIR`: copy a host directory tree into the EL71 file system (e.g. 0:\ZBin) by
 * letting the FIRMWARE write it with its own file API (there is no offline writer for the NewSGOLD FFS format).
 *
 * Context: the FS calls must run in a normal firmware task (not HISR/IRQ, not on a tiny stack, no locks held).
 * The hook is netfw's hostnet_ctl(UP) (hostnet.c, slot 402): netfw calls it from the BTPAN GBS process
 * (task T_BTPANF, 16 KB stack) in its MSG_INIT handler ~10 s after idle, and again every 10 s while the session is
 * down (EL71_NET=0) — a clean top-level message handler, nothing locked.  There the stub saves the whole guest
 * register set and redirects the task into swilib functions (sys_open/_write/_close/mkdir/isdir/stat/_read) one
 * by one: each call gets lr = HLE slot FSI_SLOT, so its return comes back here, the next call is set up, and the
 * guest runs genuine firmware code in its own task (it may block, be preempted, wait for T_FS, ...).  At the end
 * the saved registers are restored and hostnet_ctl returns to netfw as if nothing happened.
 * The copy logic is plain sequential C in a host thread ("fsimport"); it hands each call to thread F through two
 * semaphores (thread F waits only while the host prepares the next call).
 * Data/paths live in a host page mapped at FSI_BUF (guest-visible).
 *
 * Per file: stat -> same size and same bytes (read back through the firmware) = skip (idempotent); otherwise
 * open(W|Create|Truncate|BIN) + write in 16 KB chunks + close, then verify: stat size + read back + compare.
 * Directories: isdir, else mkdir + isdir.  Names: ASCII as is, UTF-8 Cyrillic -> cp1251; anything else is reported
 * and skipped.  Summary in the log ("import: ...").  Option ",exit" (`--import DIR=0:\ZBin,exit`): when done and
 * the flash has been quiet for 3 s, the runner exits 0 (flash working copy synced by the exit hooks). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <semaphore.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "el71.h"
#include "hle.h"
#include "mem.h"
#include "log.h"
#include "dev.h"
#include "ipc.h"
#include "flash.h"
#include "timers.h"
#include "nucleus.h"
#include "fsimport.h"
#include "trap.h"

#define FSI_SLOT   502                 /* runner-reserved slot: return address of every guest FS call */
#define FSI_BUF    0x0F200000u         /* guest-visible scratch (paths, data) */
#define FSI_BUFSZ  0x00010000u
#define G_PATH     (FSI_BUF + 0x0000)  /* 1 KB */
#define G_ERR      (FSI_BUF + 0x0400)
#define G_STAT     (FSI_BUF + 0x0440)  /* FSTATS: +4 size, +0x18 attr */
#define G_DATA     (FSI_BUF + 0x1000)  /* CHUNK */
#define G_RDATA    (FSI_BUF + 0x8000)  /* CHUNK */
#define CHUNK      0x4000u

#define SWILIB_PTR   0xA8F6A490u
#define SWILIB_FLASH 0xA0074000u
enum { SW_OPEN = 0x00A, SW_READ = 0x00B, SW_WRITE = 0x00C, SW_CLOSE = 0x00D, SW_MKDIR = 0x010, SW_STAT = 0x084,
       SW_ISDIR = 0x091 };
#define A_WriteOnly 0x0001u
#define A_Create    0x0100u
#define A_Truncate  0x0200u
#define A_BIN       0x8000u
#define P_WRITE     0x100u
#define P_READ      0x080u

#define MAXSPEC 8
static const char *specs[MAXSPEC];
static int nspecs;
void fsimport_add(const char *spec) { if (nspecs >= MAXSPEC) die("--import: at most %d", MAXSPEC); specs[nspecs++] = spec; }

enum { ST_OFF, ST_WAIT, ST_RUN, ST_DONE };
static volatile int state = ST_OFF;
static char host_roots[MAXSPEC][1024], fw_roots[MAXSPEC][256];
static int is_file[MAXSPEC];
static int opt_exit;
static cpu_regs_t saved;
static uint32_t swtab;
static sem_t req_sem, res_sem;
static struct { uint32_t fn, a[4]; int done; } req;
static volatile uint32_t res_r0;
static uint64_t t_start;
static htimer_t *warn_timer;

static struct {
    unsigned dirs, dirs_made, files, written, skipped, failed, calls;
    uint64_t bytes_written, bytes_total;
} st;

/* ------------------------------------------------------------------ thread F side */
static void setup_call(cpu_regs_t *r)
{
    for (int i = 0; i < 4; i++) r->r[i] = req.a[i];
    r->r[14] = HLE_SLOT_ADDR(FSI_SLOT);
    r->r[15] = req.fn & ~1u;
    if (req.fn & 1) r->cpsr |= CPSR_T;
    else r->cpsr &= ~CPSR_T;
}

static void wait_sem(sem_t *s) { while (sem_wait(s) && errno == EINTR) { } }

static void finish(cpu_regs_t *r)
{
    *r = saved;                         /* back into netfw: hostnet_ctl returns its own result */
    state = ST_DONE;
}

static void fsi_step(cpu_regs_t *r)
{
    if (state != ST_RUN) { guest_fatal(r, "fsimport: stray return to the import slot", false); return; }
    res_r0 = r->r[0];
    st.calls++;
    sem_post(&res_sem);
    wait_sem(&req_sem);
    if (req.done) finish(r);
    else setup_call(r);
}

static void *import_thread(void *arg);

bool fsimport_hook(cpu_regs_t *r)
{
    if (state != ST_WAIT) return false;
    uint32_t tcb = nu_rd(NU_CURRENT_THREAD);
    char nm[16];
    if (!tcb || nu_rd(tcb + TC_ID) != NU_ID_TASK || nu_rd(NU_INT_COUNT)) {
        LOGW("import", "hook not in a task context (thread %s): later", nu_thread_name(tcb, nm));
        return false;
    }
    swtab = *(volatile uint32_t *)(uintptr_t)SWILIB_PTR;
    if (!swtab) swtab = SWILIB_FLASH;
    LOGI("import", "start in task %s (tcb %08x, sp %08x, stack %08x-%08x), swilib %08x", nu_thread_name(tcb, nm), tcb,
         r->r[13], nu_rd(tcb + TC_STACK_START), nu_rd(tcb + TC_STACK_END), swtab);
    if (warn_timer) htimer_stop(warn_timer);
    saved = *r;
    state = ST_RUN;
    t_start = host_now_ns();
    if (ipc_spawn("fsimport", import_thread, NULL)) { LOGE("import", "cannot start thread"); state = ST_DONE; return false; }
    wait_sem(&req_sem);
    if (req.done) finish(r);
    else setup_call(r);
    return true;
}

/* ------------------------------------------------------------------ import thread */
static int32_t gcall(unsigned swi, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    uint32_t fn = *(volatile uint32_t *)(uintptr_t)(swtab + 4 * swi);
    if (!fn || fn >= 0xFFFF0000u) die("import: swilib %#x empty (%08x)", swi, fn);
    req.fn = fn;
    req.a[0] = a0; req.a[1] = a1; req.a[2] = a2; req.a[3] = a3;
    req.done = 0;
    *(volatile uint32_t *)(uintptr_t)G_ERR = 0;
    sem_post(&req_sem);
    wait_sem(&res_sem);
    return (int32_t)res_r0;
}
static uint32_t gerr(void) { return *(volatile uint32_t *)(uintptr_t)G_ERR; }

/* UTF-8 -> cp1251 (ASCII + Cyrillic); false if a character cannot be represented */
static bool to_cp1251(const char *s, char *out, size_t max)
{
    size_t n = 0;
    const unsigned char *p = (const unsigned char *)s;
    while (*p) {
        unsigned c;
        if (*p < 0x80) c = *p++;
        else if ((p[0] & 0xE0) == 0xC0 && (p[1] & 0xC0) == 0x80) { c = ((p[0] & 0x1F) << 6) | (p[1] & 0x3F); p += 2; }
        else return false;
        unsigned char o;
        if (c < 0x80) o = (unsigned char)c;
        else if (c >= 0x410 && c <= 0x44F) o = (unsigned char)(0xC0 + c - 0x410);
        else if (c == 0x401) o = 0xA8;
        else if (c == 0x451) o = 0xB8;
        else return false;
        if (c < 0x20 || o == '/' || o == '\\' || o == ':' || o == '*' || o == '?' || o == '"' || o == '<' ||
            o == '>' || o == '|') return false;
        if (n + 1 >= max) return false;
        out[n++] = (char)o;
    }
    out[n] = 0;
    return true;
}

static void set_path(const char *fw) { strcpy((char *)(uintptr_t)G_PATH, fw); }

static int g_isdir(const char *fw) { set_path(fw); int v = gcall(SW_ISDIR, G_PATH, G_ERR, 0, 0); return v > 0 && !gerr(); }

/* size via stat, -1 if missing */
static long g_size(const char *fw)
{
    set_path(fw);
    memset((void *)(uintptr_t)G_STAT, 0, 0x40);
    int v = gcall(SW_STAT, G_PATH, G_STAT, G_ERR, 0);
    if (v < 0 || gerr()) return -1;
    return (long)*(volatile uint32_t *)(uintptr_t)(G_STAT + 4);
}

/* read the file back through the firmware and compare with buf[len]; 1 = identical */
static int g_compare(const char *fw, const uint8_t *buf, size_t len)
{
    set_path(fw);
    int fd = gcall(SW_OPEN, G_PATH, 0 /* A_ReadOnly */ | A_BIN, P_READ, G_ERR);
    if (fd < 0) return 0;
    size_t off = 0;
    int same = 1;
    for (;;) {
        int n = gcall(SW_READ, (uint32_t)fd, G_RDATA, CHUNK, G_ERR);
        if (n < 0) { same = 0; break; }
        if (n == 0) break;
        if (off + (size_t)n > len || memcmp((void *)(uintptr_t)G_RDATA, buf + off, (size_t)n)) { same = 0; break; }
        off += (size_t)n;
    }
    gcall(SW_CLOSE, (uint32_t)fd, G_ERR, 0, 0);
    return same && off == len;
}

static void fail(const char *fw, const char *what, int v)
{
    st.failed++;
    LOGE("import", "FAILED %s: %s (ret %d, err %u)", fw, what, v, gerr());
}

static void import_file(const char *host, const char *fw)
{
    st.files++;
    int hfd = open(host, O_RDONLY | O_CLOEXEC);
    struct stat sb;
    if (hfd < 0 || fstat(hfd, &sb)) { fail(fw, "host open", -1); if (hfd >= 0) close(hfd); return; }
    size_t len = (size_t)sb.st_size;
    uint8_t *buf = malloc(len ? len : 1);
    size_t got = 0;
    while (buf && got < len) {
        ssize_t n = read(hfd, buf + got, len - got);
        if (n <= 0) break;
        got += (size_t)n;
    }
    close(hfd);
    if (!buf || got != len) { fail(fw, "host read", -1); free(buf); return; }
    st.bytes_total += len;
    long cur = g_size(fw);
    if (cur == (long)len && g_compare(fw, buf, len)) { st.skipped++; LOGD("import", "same %s", fw); free(buf); return; }
    set_path(fw);
    int fd = gcall(SW_OPEN, G_PATH, A_WriteOnly | A_Create | A_Truncate | A_BIN, P_READ | P_WRITE, G_ERR);
    if (fd < 0) { fail(fw, "open for write", fd); free(buf); return; }
    size_t off = 0;
    int ok = 1;
    while (off < len) {
        uint32_t n = len - off > CHUNK ? CHUNK : (uint32_t)(len - off);
        memcpy((void *)(uintptr_t)G_DATA, buf + off, n);
        int w = gcall(SW_WRITE, (uint32_t)fd, G_DATA, n, G_ERR);
        if (w != (int)n) { fail(fw, "write", w); ok = 0; break; }
        off += n;
    }
    int c = gcall(SW_CLOSE, (uint32_t)fd, G_ERR, 0, 0);
    if (ok && c < 0) { fail(fw, "close", c); ok = 0; }
    if (ok) {
        long sz = g_size(fw);
        if (sz != (long)len) { fail(fw, "verify size", (int)sz); ok = 0; }
        else if (!g_compare(fw, buf, len)) { fail(fw, "verify read-back", 0); ok = 0; }
    }
    if (ok) { st.written++; st.bytes_written += len; LOGD("import", "wrote %s (%zu B)", fw, len); }
    free(buf);
}

static int cmp_names(const void *a, const void *b) { return strcmp(*(char *const *)a, *(char *const *)b); }

static void import_dir(const char *host, const char *fw)
{
    st.dirs++;
    if (!g_isdir(fw)) {
        set_path(fw);
        int v = gcall(SW_MKDIR, G_PATH, G_ERR, 0, 0);
        if (!g_isdir(fw)) { fail(fw, "mkdir", v); return; }
        st.dirs_made++;
        LOGI("import", "mkdir %s", fw);
    }
    DIR *d = opendir(host);
    if (!d) { fail(fw, "host opendir", -1); return; }
    char **names = NULL;
    size_t n = 0, cap = 0;
    struct dirent *e;
    while ((e = readdir(d))) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, "..")) continue;
        if (n == cap) { cap = cap ? 2 * cap : 64; names = realloc(names, cap * sizeof *names); }
        names[n++] = strdup(e->d_name);
    }
    closedir(d);
    if (n) qsort(names, n, sizeof *names, cmp_names);
    for (size_t i = 0; i < n; i++) {
        char hp[2048], fp[1024], nm[512];
        snprintf(hp, sizeof hp, "%s/%s", host, names[i]);
        struct stat sb;
        if (lstat(hp, &sb)) { fail(hp, "host stat", -1); free(names[i]); continue; }
        if (!to_cp1251(names[i], nm, sizeof nm) || strlen(fw) + 1 + strlen(nm) >= 250) {
            st.failed++;
            LOGE("import", "FAILED %s: name not representable on the EL71 FS (charset/length)", hp);
            free(names[i]);
            continue;
        }
        snprintf(fp, sizeof fp, "%s\\%s", fw, nm);
        if (S_ISDIR(sb.st_mode)) import_dir(hp, fp);
        else if (S_ISREG(sb.st_mode)) import_file(hp, fp);
        else LOGW("import", "skip %s (not a regular file)", hp);
        free(names[i]);
    }
    free(names);
}

static uint64_t flash_writes(void)
{
    flash_stats_t s;
    flash_get_stats(&s);
    return s.programs + s.buffered + s.erases;
}

static void *import_thread(void *arg)
{
    (void)arg;
    uint64_t fw0 = flash_writes();
    for (int k = 0; k < nspecs; k++) {
        const char *fw_root = fw_roots[k];
        /* parent directories of the target (e.g. 0:\a\b): create each level */
        char tmp[256];
        snprintf(tmp, sizeof tmp, "%s", fw_root);
        char *last = strrchr(tmp, '\\');
        if (is_file[k] && last) last[last - tmp <= 2 ? 1 : 0] = 0;   /* "0:\\x" -> "0:\\" */
        for (char *p = strlen(tmp) > 3 ? strchr(tmp + 3, '\\') : NULL; p; p = strchr(p + 1, '\\')) {
            *p = 0;
            if (!g_isdir(tmp)) { set_path(tmp); gcall(SW_MKDIR, G_PATH, G_ERR, 0, 0); }
            *p = '\\';
        }
        if (is_file[k] && strlen(tmp) > 3 && !g_isdir(tmp)) { set_path(tmp); gcall(SW_MKDIR, G_PATH, G_ERR, 0, 0); }
        if (is_file[k]) import_file(host_roots[k], fw_root);
        else import_dir(host_roots[k], fw_root);
    }
    double secs = (host_now_ns() - t_start) / 1e9;
    LOGW("import", "%d source(s) -> %s...: %s in %.1f s: %u dirs (%u created), %u files: %u written (%llu B), %u identical "
         "(skipped), %u FAILED; total %llu B; %u firmware calls, %llu flash writes",
         nspecs, fw_roots[0], st.failed ? "DONE WITH ERRORS" : "OK", secs, st.dirs, st.dirs_made, st.files,
         st.written, (unsigned long long)st.bytes_written, st.skipped, st.failed, (unsigned long long)st.bytes_total,
         st.calls, (unsigned long long)(flash_writes() - fw0));
    log_flush();
    req.done = 1;
    sem_post(&req_sem);                  /* thread F restores netfw's registers */
    if (!opt_exit) return NULL;
    uint64_t last = flash_writes(), t_change = host_now_ns();
    for (int i = 0; i < 240; i++) {      /* <= 60 s: wait for 3 s without flash program/erase */
        struct timespec ts = { 0, 250 * 1000000L };
        nanosleep(&ts, NULL);
        uint64_t w = flash_writes(), now = host_now_ns();
        if (w != last) { last = w; t_change = now; }
        if (now - t_change >= 3000000000ull) break;
    }
    LOGW("import", "flash quiet: runner exit (%s)", st.failed ? "exit code 3: some files failed" : "exit code 0");
    log_flush();
    ipc_request_exit(st.failed ? 3 : 0);
    return NULL;
}

static void no_hook_warn(void *o)
{
    (void)o;
    if (state == ST_WAIT)
        LOGW("import", "still waiting for the hook (netfw hostnet_ctl from BTPAN): is netfw in the image?");
}

static void parse_spec(int k)
{
    char spec[1400];
    char *host_root = host_roots[k], *fw_root = fw_roots[k];
    snprintf(spec, sizeof spec, "%s", specs[k]);
    char *c = strrchr(spec, ',');
    if (c && !strcmp(c, ",exit")) { opt_exit = 1; *c = 0; }
    char *eq = strchr(spec, '=');
    if (eq) { *eq = 0; snprintf(fw_root, 256, "%s", eq + 1); }
    snprintf(host_root, 1024, "%s", spec);
    size_t hl = strlen(host_root);
    while (hl > 1 && host_root[hl - 1] == '/') host_root[--hl] = 0;
    if (!eq) {
        const char *b = strrchr(host_root, '/');
        snprintf(fw_root, 256, "0:\\%s", b ? b + 1 : host_root);
    }
    size_t fl = strlen(fw_root);
    while (fl > 3 && fw_root[fl - 1] == '\\') fw_root[--fl] = 0;
    struct stat sb;
    if (stat(host_root, &sb) || !(S_ISDIR(sb.st_mode) || S_ISREG(sb.st_mode)))
        die("--import: %s is not a directory or file", host_root);
    is_file[k] = S_ISREG(sb.st_mode);
    if (fl < 4 || fw_root[1] != ':' || fw_root[2] != '\\') die("--import: target '%s' must look like 0:\\NAME", fw_root);
    LOGI("import", "armed: %s %s -> %s", is_file[k] ? "file" : "dir", host_root, fw_root);
}

static int fsimport_init(void)
{
    if (!nspecs) return 0;
    for (int k = 0; k < nspecs; k++) parse_spec(k);
    mem_map_anon(FSI_BUF, FSI_BUFSZ, PROT_READ | PROT_WRITE, "fsimport-buf");
    sem_init(&req_sem, 0, 0);
    sem_init(&res_sem, 0, 0);
    hle_bind_fn(FSI_SLOT, (void *)fsi_step, HLE_NOCOUNT, "fsimport_step");
    state = ST_WAIT;
    warn_timer = htimer_new("fsimport", no_hook_warn, NULL);
    htimer_mod_in(warn_timer, 180ull * 1000000000ull);
    LOGI("import", "%d source(s) armed%s; starts in the netfw BTPAN task ~10 s after idle", nspecs,
         opt_exit ? ", runner exits when done" : "");
    return 0;
}

static void fsimport_fini(void)
{
    if (state == ST_WAIT) LOGW("import", "runner exit before the import started (hook never called)");
    else if (state == ST_RUN) LOGE("import", "runner exit while the import was running: files may be incomplete");
}

EL71_DEVICE(fsimport, .init = fsimport_init, .fini = fsimport_fini, .prio = 160);
