/* trap.c — signal handlers for guest faults: MMIO/ITCM via the decoder, ITCM exec redirect, udf (SExit and
 * registered udf handlers), unknown instructions, SIGBUS, SIGSYS; PC counters (trap.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <ucontext.h>
#include <unistd.h>
#include <errno.h>
#include <stddef.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <linux/seccomp.h>
#include <linux/filter.h>
#include "trap.h"
#include "decode.h"
#include "mem.h"
#include "log.h"
#include "hle.h"
#include "gbsdiag.h"
#include "baseband.h"
#include "crash.h"

void (*trap_fatal_hook)(cpu_regs_t *r, const char *what);

/* ---------------- registries ---------------- */
static struct { uint32_t lo, hi; trap_fault_fn fn; } fault_hooks[32];
static int nfault;
static struct { uint32_t mask, val; bool thumb; trap_insn_fn fn; const char *name; } insn_hooks[64];
static int ninsn;
static struct { uint32_t lo, hi; trap_udf_fn fn; const char *name; } udf_hooks[64];
static int nudf;
static struct { uint32_t addr; trap_itcm_fn fn; const char *name; } itcm_hooks[32];
static int nitcm;

void trap_register_fault(uint32_t lo, uint32_t hi, trap_fault_fn fn)
{
    if (nfault == (int)ARRAY_SIZE(fault_hooks)) die("trap: too many fault hooks");
    fault_hooks[nfault++] = (typeof(fault_hooks[0])){ lo, hi, fn };
}
void trap_register_insn(uint32_t mask, uint32_t val, bool thumb, trap_insn_fn fn, const char *name)
{
    if (ninsn == (int)ARRAY_SIZE(insn_hooks)) die("trap: too many insn hooks");
    insn_hooks[ninsn++] = (typeof(insn_hooks[0])){ mask, val, thumb, fn, name };
}
void trap_register_udf(uint32_t lo, uint32_t hi, trap_udf_fn fn, const char *name)
{
    if (nudf == (int)ARRAY_SIZE(udf_hooks)) die("trap: too many udf hooks");
    udf_hooks[nudf++] = (typeof(udf_hooks[0])){ lo, hi, fn, name };
}
void trap_register_itcm_exec(uint32_t addr, trap_itcm_fn fn, const char *name)
{
    if (nitcm == (int)ARRAY_SIZE(itcm_hooks)) die("trap: too many itcm hooks");
    itcm_hooks[nitcm++] = (typeof(itcm_hooks[0])){ addr & ~1u, fn, name };
}

/* ---------------- trap-site table (patches.bin) ---------------- */
static trap_site_t *sites;
static uint32_t nsites;
static trap_site_fn site_fn[SITE_NKINDS];
static const char *site_kind_names[SITE_NKINDS] = { "?", "SVC_NOP", "SVC_SEXIT", "SVC_4", "SVC_SWI", "MRS_CPSR",
                                                    "MSR_CPSR", "EXC", "CP" };

const char *trap_site_kind_name(int k) { return k > 0 && k < SITE_NKINDS ? site_kind_names[k] : "?"; }
void trap_register_site_kind(int kind, trap_site_fn fn) { if (kind > 0 && kind < SITE_NKINDS) site_fn[kind] = fn; }

int trap_load_sites(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { LOGW("trap", "%s: %s", path, strerror(errno)); return -1; }
    uint8_t hdr[128];
    uint32_t h[7];
    if (fread(hdr, 1, 128, f) != 128 || memcmp(hdr, "EL71PTCH", 8)) { fclose(f); LOGE("trap", "%s: not a patches.bin", path); return -1; }
    memcpy(h, hdr + 8, sizeof h);   /* version, image_size, n_edits, n_sites, n_hle, slot_base */
    if (h[0] != 1 || h[5] != HLE_SLOT_BASE) { fclose(f); LOGE("trap", "%s: version %u / slot base %08x unsupported", path, h[0], h[5]); return -1; }
    for (uint32_t i = 0; i < h[2]; i++) {           /* skip edits {u32 off; u16 len; u16 kind; old[len]; new[len]; pad4} */
        uint8_t e[8];
        if (fread(e, 1, 8, f) != 8) goto trunc;
        uint16_t len = e[4] | e[5] << 8;
        long skip = 2 * len;
        skip += (-(8 + skip)) & 3;
        if (fseek(f, skip, SEEK_CUR)) goto trunc;
    }
    free(sites);
    sites = calloc(h[3] ? h[3] : 1, sizeof *sites);
    for (uint32_t i = 0; i < h[3]; i++) {
        uint8_t e[16];
        if (fread(e, 1, 16, f) != 16) goto trunc;
        memcpy(&sites[i].addr, e, 4);
        memcpy(&sites[i].orig, e + 4, 4);
        memcpy(&sites[i].arg, e + 8, 4);
        memcpy(&sites[i].imm, e + 12, 2);
        sites[i].kind = e[14];
        sites[i].flags = e[15];
    }
    nsites = h[3];
    fclose(f);
    LOGI("trap", "%s: %u trap sites", path, nsites);
    return nsites;
trunc:
    fclose(f);
    LOGE("trap", "%s: truncated", path);
    return -1;
}

static int site_cmp(const void *a, const void *b)
{
    uint32_t x = ((const trap_site_t *)a)->addr, y = ((const trap_site_t *)b)->addr;
    return x < y ? -1 : x > y;
}

int trap_add_sites(const trap_site_t *add, unsigned n)
{
    if (!n) return nsites;
    trap_site_t *s = realloc(sites, (nsites + n) * sizeof *s);
    if (!s) return -1;
    sites = s;
    for (unsigned i = 0; i < n; i++) {
        trap_site_t *old = (trap_site_t *)trap_site_find(add[i].addr);
        if (old) *old = add[i];
        else sites[nsites++] = add[i];
        qsort(sites, nsites, sizeof *sites, site_cmp);
    }
    return nsites;
}

const trap_site_t *trap_site_find(uint32_t pc)
{
    uint32_t lo = 0, hi = nsites;
    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;
        if (sites[mid].addr < pc) lo = mid + 1;
        else hi = mid;
    }
    return lo < nsites && sites[lo].addr == pc ? &sites[lo] : NULL;
}

bool arm_cond_passed(uint32_t cond, uint32_t cpsr)
{
    bool n = cpsr >> 31 & 1, z = cpsr >> 30 & 1, c = cpsr >> 29 & 1, v = cpsr >> 28 & 1, res;
    switch (cond >> 1) {
    case 0: res = z; break;
    case 1: res = c; break;
    case 2: res = n; break;
    case 3: res = v; break;
    case 4: res = c && !z; break;
    case 5: res = n == v; break;
    case 6: res = !z && n == v; break;
    default: return true;   /* AL (and NV, unused on v5 for these sites) */
    }
    return (cond & 1) ? !res : res;
}

/* ---------------- PC counters ---------------- */
#define PCC_BITS 15
#define PCC_SIZE (1u << PCC_BITS)
static struct { uint32_t key_pc, addr, lr; uint8_t kind, used; uint64_t n; } pcc[PCC_SIZE];
static uint64_t kind_total[TK_NKINDS];
static uint64_t pcc_dropped;
static const char *kind_name[TK_NKINDS] = { "mmio", "itcm-data", "itcm-exec", "udf", "insn", "svc", "faulthook", "hle" };

void pc_count_addr(int kind, uint32_t pc, uint32_t addr)
{
    kind_total[kind]++;
    uint32_t h = ((pc * 2654435761u) ^ (kind * 0x9E37u)) >> (32 - PCC_BITS);
    for (unsigned probe = 0; probe < 64; probe++, h = (h + 1) & (PCC_SIZE - 1)) {
        if (!pcc[h].used) { pcc[h].used = 1; pcc[h].key_pc = pc; pcc[h].kind = kind; pcc[h].n = 1; pcc[h].addr = addr; pcc[h].lr = bus_cur_lr; return; }
        if (pcc[h].key_pc == pc && pcc[h].kind == kind) { pcc[h].n++; pcc[h].addr = addr; pcc[h].lr = bus_cur_lr; return; }
    }
    pcc_dropped++;
}
void pc_count(int kind, uint32_t pc) { pc_count_addr(kind, pc, 0); }

uint64_t trap_total(int kind) { return kind < TK_NKINDS ? kind_total[kind] : 0; }

void pc_counters_dump(int n)
{
    static uint32_t idx[PCC_SIZE];
    unsigned m = 0;
    for (unsigned i = 0; i < PCC_SIZE; i++) if (pcc[i].used) idx[m++] = i;
    char line[256];
    int k = 0;
    for (int i = 0; i < TK_NKINDS; i++)
        if (kind_total[i]) k += snprintf(line + k, sizeof line - k, " %s=%llu", kind_name[i], (unsigned long long)kind_total[i]);
    LOGI("stats", "trap totals:%s%s", k ? line : " none", pcc_dropped ? " (counter table overflow)" : "");
    for (int t = 0; t < n && (unsigned)t < m; t++) {         /* partial selection sort, n is small */
        unsigned best = t;
        for (unsigned j = t + 1; j < m; j++) if (pcc[idx[j]].n > pcc[idx[best]].n) best = j;
        uint32_t tmp = idx[t]; idx[t] = idx[best]; idx[best] = tmp;
        LOGI("stats", "top%-3d %-9s pc=%08x  %10llu  addr=%08x lr=%08x", t + 1, kind_name[pcc[idx[t]].kind],
             pcc[idx[t]].key_pc, (unsigned long long)pcc[idx[t]].n, pcc[idx[t]].addr, pcc[idx[t]].lr);
    }
}

/* ---------------- common ---------------- */
bool guest_fatal(cpu_regs_t *r, const char *what, bool allow_continue)
{
    char ib[48];
    LOGE("guest", "STOP: %s at pc=%08x [%s]", what, r->r[15], decode_insn_str(r->r[15], r->cpsr & CPSR_T, ib, sizeof ib));
    log_guest_state(LOG_ERR, "guest", r);
    gbs_pool_census(LOG_ERR);
    dsp_audio_fatal_dump(LOG_ERR);
    if (trap_fatal_hook) { crash_capture(r, what, 3); trap_fatal_hook(r, what); return false; }
    if (allow_continue && g_opts.sexit_warn) { crash_hint(CK_NONE, 0, false); LOGW("guest", "--sexit=warn: continuing"); return true; }
    crash_stop(r, what, 3);       /* crash report + crash screen (--crash-screen), then exit 3 or restart */
}

uint32_t itcm_exec_target(uint32_t pc)
{
    if (pc < ITCM_LO_SIZE) return ITCM_LO_FLASH + pc;
    if (pc >= ITCM_HI_OFF && pc < ITCM_HI_OFF + ITCM_HI_SIZE) return ITCM_HI_FLASH + (pc - ITCM_HI_OFF);
    return 0;
}

static NORETURN void host_crash(int sig, const cpu_regs_t *r, uint32_t addr)
{
    LOGE("trap", "RUNNER BUG: signal %d (%s) in host code pc=%08x lr=%08x addr=%08x", sig, strsignal(sig), r->r[15],
         r->r[14], addr);
    log_guest_state(LOG_ERR, "trap", r);
    char what[120];
    snprintf(what, sizeof what, "RUNNER BUG: signal %d (%s) in host code, addr=%08x", sig, strsignal(sig), addr);
    crash_hint(CK_RUNNER, addr, true);
    crash_stop(r, what, 4);
}

static cpu_regs_t *ctx_regs(void *ctx) { return (cpu_regs_t *)&((ucontext_t *)ctx)->uc_mcontext.arm_r0; }

/* ---------------- SIGSEGV ---------------- */
static void on_segv(int sig, siginfo_t *si, void *ctx)
{
    cpu_regs_t *r = ctx_regs(ctx);
    uint32_t pc = r->r[15], addr = (uint32_t)(uintptr_t)si->si_addr;
    if (host_pc(pc)) {
        /* direct HLE stubs run on the guest stack; with DTCM shadowed (qemu-arm) that stack may be in 0x2000.. */
        if (addr >= DTCM_BASE && addr < lowshadow_limit && decode_exec_mem(r, addr) == DEC_OK) return;
        host_crash(sig, r, addr);
    }
    bool is_exec = pc < ITCM_SIZE || addr == pc;

    if (pc < ITCM_SIZE) {                                  /* execution in ITCM */
        pc_count(TK_ITCM_EXEC, pc);
        for (int i = 0; i < nitcm; i++)
            if (itcm_hooks[i].addr == pc) {
                int rc = itcm_hooks[i].fn(r);
                if (rc != TRAP_UNHANDLED) return;
            }
        uint32_t t = itcm_exec_target(pc);
        if (t && mem_readable(t, 4)) {
            LOGT("trap", "itcm exec %04x -> %08x lr=%08x", pc, t, r->r[14]);
            r->r[15] = t;
            return;
        }
        crash_hint(CK_PREFETCH_ABORT, pc, true);
        guest_fatal(r, "execution in ITCM outside the copied ranges", false);
        return;
    }
    /* A53 (ARMv8 AArch32) has no SWP/SWPB: the 32-bit kernel emulates it (CONFIG_SWP_EMULATION) and, if the access
     * faults, reports SIGSEGV with si_addr = pc of the swp (swp_emulate.c set_segfault).  Recover the real address
     * from Rn so the MMIO decoder handles it as on qemu-arm (M2-T1, seen in el71test arm_mmio on the phone). */
    if (addr == pc && !(r->cpsr & CPSR_T) && mem_readable(pc, 4)) {
        uint32_t insn = *(uint32_t *)(uintptr_t)pc;
        if ((insn & 0x0FB00FF0) == 0x01000090) { addr = r->r[(insn >> 16) & 15]; is_exec = false; }
    }
    for (int i = 0; i < nfault; i++)
        if (addr >= fault_hooks[i].lo && addr < fault_hooks[i].hi) {
            int rc = fault_hooks[i].fn(r, addr, is_exec);
            if (rc != TRAP_UNHANDLED) { pc_count(TK_FAULTHOOK, pc); return; }
        }
    if (is_exec) {
        char what[96];
        snprintf(what, sizeof what, "jump to unmapped address %08x", addr);
        crash_hint(CK_PREFETCH_ABORT, addr, true);
        guest_fatal(r, what, false);
        return;
    }
    int rc = decode_exec_mem(r, addr);
    if (rc == DEC_OK) return;
    char what[96];
    snprintf(what, sizeof what, rc == DEC_UNSUPPORTED ? "unsupported faulting insn, addr=%08x" : "wild access to %08x", addr);
    crash_hint(rc == DEC_UNSUPPORTED ? CK_UNDEF : CK_DATA_ABORT, addr, true);
    guest_fatal(r, what, false);
}

/* ---------------- SIGILL / SIGTRAP ---------------- */
static void on_ill(int sig, siginfo_t *si, void *ctx)
{
    cpu_regs_t *r = ctx_regs(ctx);
    uint32_t pc = r->r[15];
    if (host_pc(pc)) host_crash(sig, r, (uint32_t)(uintptr_t)si->si_addr);
    bool thumb = r->cpsr & CPSR_T;
    if (!mem_readable(pc, thumb ? 2 : 4) && !(pc >= VMWIN_BASE && pc < VMWIN_BASE + VMWIN_SIZE)) {
        crash_hint(CK_PREFETCH_ABORT, pc, true);
        guest_fatal(r, "SIGILL at unreadable pc", false);
        return;
    }
    uint32_t insn = thumb ? *(uint16_t *)(uintptr_t)pc : *(uint32_t *)(uintptr_t)pc;
    unsigned isz = thumb ? 2 : 4;
    bool is_udf = thumb ? (insn & 0xFF00) == 0xDE00 : (insn & 0xFFF000F0) == 0xE7F000F0;

    if (is_udf) {
        uint32_t imm = thumb ? insn & 0xFF : ((insn >> 4) & 0xFFF0) | (insn & 0xF);
        pc_count(TK_UDF, pc);
        const trap_site_t *site = trap_site_find(pc);
        if (site && (site->flags & SITEF_EXT)) isz = 4;     /* THUMB svc 0xC7 + 16-bit number */
        if (site) {
            if ((site->flags & SITEF_COND) && !thumb && !arm_cond_passed(site->orig >> 28, r->cpsr)) {
                r->r[15] += 4;                           /* original insn's condition failed: it was a no-op */
                return;
            }
            if (site_fn[site->kind]) {
                int rc = site_fn[site->kind](r, site);
                if (rc != TRAP_UNHANDLED) return;
            }
        }
        for (int i = 0; i < nudf; i++)
            if (imm >= udf_hooks[i].lo && imm <= udf_hooks[i].hi) {
                int rc = udf_hooks[i].fn(r, imm, thumb);
                if (rc == TRAP_DONE) return;
                if (rc == TRAP_RETRY) return;
            }
        char what[160];
        if (site && site->kind == SITE_SVC_SEXIT)
            snprintf(what, sizeof what, "HLE-SExit: svc %u (site %s%s) r0=%08x", site->arg, trap_site_kind_name(site->kind),
                     (site->flags & SITEF_DEAD) ? ",DEAD" : "", r->r[0]);
        else if (site)
            snprintf(what, sizeof what, "unhandled trap site %s (orig %0*x, svc/arg %x%s%s)", trap_site_kind_name(site->kind),
                     thumb ? 4 : 8, site->orig, site->arg, (site->flags & SITEF_DEAD) ? ", DEAD: inside an HLE'd body" : "",
                     (site->flags & SITEF_PATCHSCAN) ? ", user patch" : "");
        else snprintf(what, sizeof what, "HLE-SExit: udf #0x%x (no site entry) r0=%08x", imm, r->r[0]);
        crash_hint(site && site->kind != SITE_SVC_SEXIT ? CK_UNDEF : CK_SEXIT, 0, false);
        if (guest_fatal(r, what, !site || site->kind == SITE_SVC_SEXIT)) r->r[15] += isz;
        return;
    }
    for (int i = ninsn - 1; i >= 0; i--)          /* latest registration wins */
        if (insn_hooks[i].thumb == thumb && (insn & insn_hooks[i].mask) == insn_hooks[i].val) {
            int rc = insn_hooks[i].fn(r, insn, thumb);
            if (rc != TRAP_UNHANDLED) { pc_count(TK_INSN, pc); return; }
        }
    pc_count(TK_INSN, pc);
    char what[96];
    bool cp = !thumb && (insn & 0x0F000010) == 0x0E000010;
    snprintf(what, sizeof what, "%s %s%s(signal %d)", cp ? "unhandled coprocessor op" : "unknown instruction",
             cp ? ((insn >> 8 & 15) == 15 ? "CP15 " : (insn >> 8 & 15) == 14 ? "CP14 " : "") : "",
             cp ? ((insn & (1u << 20)) ? "MRC " : "MCR ") : "", sig);
    crash_hint(CK_UNDEF, 0, false);
    guest_fatal(r, what, false);
}

/* qemu-arm raises SIGILL for `msr cpsr_c, rX` in user mode while the A53 silently ignores the control field
 * (DESIGN §3.2).  Default hook = phone semantics: apply only the flags field (NZCVQ), ignore c/x/s.  T4 replaces
 * this for inline sites that must update vcpsr (register a later hook or patch them to udf). */
static int msr_cpsr_user(cpu_regs_t *r, uint32_t insn, bool thumb)
{
    (void)thumb;
    uint32_t v = (insn & (1u << 25)) ? ({ uint32_t i8 = insn & 0xFF, rot = ((insn >> 8) & 15) * 2;
                                          rot ? (i8 >> rot) | (i8 << (32 - rot)) : i8; })
                                       : r->r[insn & 15];
    if (insn & (1u << 19)) r->cpsr = (r->cpsr & ~0xF8000000u) | (v & 0xF8000000u);
    if (log_once(0x2000000000000000ull | r->r[15]))
        LOGD("trap", "msr cpsr (mask %x) <- %08x at pc=%08x ignored (user mode)", (insn >> 16) & 15, v, r->r[15]);
    r->r[15] += 4;
    return TRAP_DONE;
}

/* Placeholder for image sites MSR_CPSR / MRS_CPSR until vcpu (M1-T4) registers real handlers via
 * trap_register_site_kind(): A53 user-mode semantics (msr: flags only; mrs: flags | SYS mode, I=F=1). */
static int site_cpsr_default(cpu_regs_t *r, const trap_site_t *site)
{
    if (site->flags & SITEF_THUMB) return TRAP_UNHANDLED;
    uint32_t insn = site->orig;
    if (log_once(0x3000000000000000ull | site->addr))
        LOGW("trap", "%s site %08x (orig %08x): placeholder user-mode semantics, no vcpu yet", trap_site_kind_name(site->kind),
             site->addr, insn);
    if (site->kind == SITE_MSR_CPSR && (insn & 0x0DB0F000) == 0x0120F000 && !(insn & (1u << 22)))
        return msr_cpsr_user(r, insn, false);
    if (site->kind == SITE_MRS_CPSR && (insn & 0x0FBF0FFF) == 0x010F0000 && !(insn & (1u << 22))) {
        unsigned rd = (insn >> 12) & 15;
        if (rd == 15) return TRAP_UNHANDLED;
        r->r[rd] = (r->cpsr & 0xF8000000u) | 0xDF;
        r->r[15] += 4;
        return TRAP_DONE;
    }
    return TRAP_UNHANDLED;
}

/* ---------------- SIGBUS ---------------- */
static void on_bus(int sig, siginfo_t *si, void *ctx)
{
    cpu_regs_t *r = ctx_regs(ctx);
    uint32_t addr = (uint32_t)(uintptr_t)si->si_addr;
    if (host_pc(r->r[15])) host_crash(sig, r, addr);
    char what[96];
    snprintf(what, sizeof what, "data abort (SIGBUS, misaligned?) addr=%08x", addr);
    crash_hint(CK_DATA_ABORT, addr, true);
    guest_fatal(r, what, false);
}

/* ---------------- SIGSYS (seccomp safety net on the phone) ---------------- */
volatile unsigned trap_sys_count;
static void on_sys(int sig, siginfo_t *si, void *ctx)
{
    cpu_regs_t *r = ctx_regs(ctx);
    (void)sig;
    bool thumb = r->cpsr & CPSR_T;
    uint32_t at = r->r[15] - (thumb ? 2 : 4);              /* kernel already stepped over the svc */
    pc_count(TK_SYS, at);
    trap_sys_count++;
    /* svc in code the image patches cannot know: ELFs loaded into RAM by ElfPack (e.g. 4:\ZBin\Daemons) call the
     * library with `svc N` (ARM N = imm24, Thumb imm8 or 0xC7 + next halfword).  Same semantics as an image site
     * of kind SVC_SWI (swi.c, the ElfPack SWI vector); numbers < 5 keep their image meaning -> fatal as before. */
    if (site_fn[SITE_SVC_SWI] && mem_readable(at, thumb ? 2 : 4)) {
        trap_site_t s = { .addr = at, .kind = SITE_SVC_SWI, .flags = thumb ? SITEF_THUMB : 0 };
        bool ok = false;
        if (!thumb) {
            uint32_t insn = *(uint32_t *)(uintptr_t)at;
            if ((insn & 0x0F000000u) == 0x0F000000u) { s.orig = insn; s.arg = insn & 0xFFFFFFu; ok = s.arg >= 5; }
        } else {
            uint16_t insn = *(uint16_t *)(uintptr_t)at;
            if ((insn & 0xFF00) == 0xDF00) {
                s.orig = insn;
                s.arg = insn & 0xFF;
                if (s.arg == 0xC7 && mem_readable(at + 2, 2)) { s.arg = *(uint16_t *)(uintptr_t)(at + 2); s.flags |= SITEF_EXT; }
                ok = s.arg >= 5;
            }
        }
        if (ok) {
            if (log_once(0x5359530000000000ull | at))
                LOGI("trap", "svc %#x at %08x (RAM code, e.g. an ELF): served as ElfPack swi", s.arg, at);
            if (site_fn[SITE_SVC_SWI](r, &s) == TRAP_DONE) return;
        }
    }
    char what[128];
    snprintf(what, sizeof what, "missed svc @%08x (syscall %d, r7=%u): add the site to mkimage", at, si->si_syscall, r->r[7]);
    r->r[15] = at;
    crash_hint(CK_MISSED_SVC, 0, false);
    if (guest_fatal(r, what, true)) { r->r[15] = at + (thumb ? 2 : 4); r->r[0] = 0; }
}

/* Safety net for svc the image patches missed (DESIGN §3.4): a syscall whose return address lies in a guest range
 * (low RAM/TCM/HLE slots < 0x10000000, the big ELF heap 80100000..9FFFFFFF of dev/exthp.c, or flash/SDRAM/VM window/
 * flash alias A0000000..B3FFFFFF) traps to SIGSYS
 * (trap.c on_sys); everything else is allowed.  Filtering by guest range (not "runner text only") keeps the
 * vdso syscall fallback and the kernel sigpage working.  TSYNC: all threads (only thread F runs guest code). */
int trap_install_seccomp(void)
{
    struct sock_filter flt[] = {
        BPF_STMT(BPF_LD | BPF_W | BPF_ABS, offsetof(struct seccomp_data, instruction_pointer)),
        BPF_JUMP(BPF_JMP | BPF_JGE | BPF_K, 0x10000000u, 0, 3),          /* < 0x10000000 -> trap */
        BPF_JUMP(BPF_JMP | BPF_JGE | BPF_K, 0x80000000u, 0, 1),          /* runner/heap/stacks -> allow */
        BPF_JUMP(BPF_JMP | BPF_JGE | BPF_K, FLASH_ALIAS + FLASH_SIZE, 0, 1), /* 80000000..B3FFFFFF -> trap */
        BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ALLOW),
        BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_TRAP),
    };
    struct sock_fprog prog = { ARRAY_SIZE(flt), flt };
    prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0);
    int rc = syscall(SYS_seccomp, SECCOMP_SET_MODE_FILTER, SECCOMP_FILTER_FLAG_TSYNC, &prog);
    if (rc) rc = syscall(SYS_seccomp, SECCOMP_SET_MODE_FILTER, 0, &prog);   /* TSYNC unsupported: thread F only */
    if (rc) LOGW("trap", "seccomp unavailable (%s): svc safety net off", strerror(errno));
    else LOGI("trap", "seccomp: syscalls from guest ranges (<10000000, 80000000-B3FFFFFF) trap to SIGSYS");
    return rc;
}

/* ---------------- init ---------------- */
static void install(int sig, void (*h)(int, siginfo_t *, void *))
{
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = h;
    sa.sa_flags = SA_SIGINFO | SA_ONSTACK;
    sigemptyset(&sa.sa_mask);
    sigaddset(&sa.sa_mask, SIGRTMIN);
    sigaddset(&sa.sa_mask, SIGRTMIN + 1);
    sigaddset(&sa.sa_mask, SIGALRM);
    if (sigaction(sig, &sa, NULL)) die("trap: sigaction %d failed", sig);
}

void trap_init(void)
{
    static char altstack[64 * 1024] __attribute__((aligned(16)));
    stack_t ss = { .ss_sp = altstack, .ss_size = sizeof altstack, .ss_flags = 0 };
    if (sigaltstack(&ss, NULL)) die("trap: sigaltstack failed");
    install(SIGSEGV, on_segv);
    install(SIGILL, on_ill);
    install(SIGTRAP, on_ill);   /* kernel breakpoint hooks turn some udf encodings into SIGTRAP */
    install(SIGBUS, on_bus);
    install(SIGSYS, on_sys);
    trap_register_insn(0x0DB0F000, 0x0120F000, false, msr_cpsr_user, "msr cpsr (user-mode semantics)");
    trap_register_site_kind(SITE_MSR_CPSR, site_cpsr_default);
    trap_register_site_kind(SITE_MRS_CPSR, site_cpsr_default);
}
