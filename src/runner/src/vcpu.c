/* vcpu.c — virtual CPSR control field, banked registers, mrs/msr trap sites, IRQ-mask and WFI HLE stubs
 * (DESIGN §3.2, §4.2, §4.5; vcpu.h).  M1-T4. */
#define _GNU_SOURCE
#include <time.h>
#include <string.h>
#include "vcpu.h"
#include "hle.h"
#include "trap.h"
#include "log.h"
#include "timers.h"

vcpu_t vcpu = { .cpsr = MODE_SVC | PSR_IF };

static int bank_of(uint32_t mode)
{
    switch (mode & PSR_MODE) {
    case MODE_FIQ: return 1;
    case MODE_IRQ: return 2;
    case MODE_SVC: return 3;
    case MODE_ABT: return 4;
    case MODE_UND: return 5;
    default: return 0;   /* USR, SYS (and invalid modes) */
    }
}

const char *vcpu_mode_name(uint32_t mode)
{
    switch (mode & PSR_MODE) {
    case MODE_USR: return "usr";
    case MODE_FIQ: return "fiq";
    case MODE_IRQ: return "irq";
    case MODE_SVC: return "svc";
    case MODE_ABT: return "abt";
    case MODE_UND: return "und";
    case MODE_SYS: return "sys";
    default: return "???";
    }
}

void vcpu_write_control(cpu_regs_t *r, uint32_t c)
{
    uint32_t old = vcpu.cpsr, nmode = c & PSR_MODE;
    int ob = bank_of(old), nb = bank_of(nmode);
    if (ob != nb) {
        vcpu.bank_sp[ob] = r->r[13];
        vcpu.bank_lr[ob] = r->r[14];
        if (ob == 1) { memcpy(vcpu.fiq_r8_12, &r->r[8], 20); memcpy(&r->r[8], vcpu.usr_r8_12, 20); }
        if (nb == 1) { memcpy(vcpu.usr_r8_12, &r->r[8], 20); memcpy(&r->r[8], vcpu.fiq_r8_12, 20); }
        r->r[13] = vcpu.bank_sp[nb];
        r->r[14] = vcpu.bank_lr[nb];
        vcpu.n_mode_switch++;
        LOGT("vcpu", "mode %s -> %s (sp %08x) pc=%08x", vcpu_mode_name(old), vcpu_mode_name(nmode), r->r[13], r->r[15]);
    }
    if ((old & PSR_MODE) == MODE_USR && nmode != MODE_USR && log_once(0x5600000000000000ull | r->r[15]))
        LOGD("vcpu", "control write %02x in USR mode honoured (pc=%08x)", c & 0xFF, r->r[15]);
    vcpu.cpsr = c & (PSR_MODE | PSR_IF);
}

/* ---------------- IRQ layer hooks (M1-T5 overrides) ---------------- */
__attribute__((weak)) bool vcpu_irq_poll(cpu_regs_t *r) { (void)r; return false; }
__attribute__((weak)) bool vcpu_irq_pending(void) { return false; }
__attribute__((weak)) void vcpu_wait_event(uint64_t max_ns)
{
    timers_run_due();
    uint64_t now = host_now_ns(), dl = timers_next_deadline();
    uint64_t wait = dl == UINT64_MAX ? max_ns : dl > now ? dl - now : 0;
    if (wait > max_ns) wait = max_ns;
    if (wait) {
        struct timespec ts = { (time_t)(wait / 1000000000u), (long)(wait % 1000000000u) };
        nanosleep(&ts, NULL);
    }
    timers_run_due();
}

bool vcpu_safe_point(cpu_regs_t *r)
{
    if (vcpu.cpsr & PSR_I) return false;
    return vcpu_irq_poll(r);
}

static void (*idle_hooks[8])(void);
static unsigned n_idle_hooks;
void vcpu_add_idle_hook(void (*fn)(void))
{
    for (unsigned i = 0; i < n_idle_hooks; i++) if (idle_hooks[i] == fn) return;
    if (n_idle_hooks == ARRAY_SIZE(idle_hooks)) die("vcpu: too many idle hooks");
    idle_hooks[n_idle_hooks++] = fn;
}
void vcpu_run_idle_hooks(void) { for (unsigned i = 0; i < n_idle_hooks; i++) idle_hooks[i](); }

void vcpu_wfi(uint64_t max_ns)
{
    vcpu_run_idle_hooks();
    if (!vcpu_irq_pending()) vcpu_wait_event(max_ns);
}

/* ---------------- mrs/msr trap sites (image udf, kinds MRS_CPSR / MSR_CPSR) ---------------- */
static uint32_t ror32(uint32_t v, unsigned s) { s &= 31; return s ? (v >> s) | (v << (32 - s)) : v; }

static int site_msr(cpu_regs_t *r, const trap_site_t *site)
{
    if (site->flags & SITEF_THUMB) return TRAP_UNHANDLED;
    uint32_t insn = site->orig;
    bool imm = insn & (1u << 25);
    if ((insn & 0x0DB0F000u) != 0x0120F000u || (insn & (1u << 22))) return TRAP_UNHANDLED;   /* not msr CPSR */
    if (!imm && (insn & 0xFF0u)) return TRAP_UNHANDLED;
    uint32_t v = imm ? ror32(insn & 0xFF, ((insn >> 8) & 15) * 2) : r->r[insn & 15];
    if ((insn & 15) == 15 && !imm) v = r->r[15] + 8;
    unsigned mask = (insn >> 16) & 15;
    bool was_masked = vcpu.cpsr & PSR_I;
    if (mask & 8) r->cpsr = (r->cpsr & ~0xF8000000u) | (v & 0xF8000000u);
    vcpu.n_msr++;
    r->r[15] += 4;
    if (mask & 1) {
        vcpu_write_control(r, v & 0xFF);
        LOGT("vcpu", "msr site %08x: cpsr_c <- %02x", site->addr, v & 0xFF);
        if (was_masked && !(vcpu.cpsr & PSR_I)) vcpu_safe_point(r);
    }
    return TRAP_DONE;
}

static int site_mrs(cpu_regs_t *r, const trap_site_t *site)
{
    if (site->flags & SITEF_THUMB) return TRAP_UNHANDLED;
    uint32_t insn = site->orig;
    if ((insn & 0x0FBF0FFFu) != 0x010F0000u || (insn & (1u << 22))) return TRAP_UNHANDLED;   /* not mrs CPSR */
    unsigned rd = (insn >> 12) & 15;
    if (rd == 15) return TRAP_UNHANDLED;
    r->r[rd] = vcpu_cpsr_full(r) & ~CPSR_T;   /* executed in ARM state */
    vcpu.n_mrs++;
    r->r[15] += 4;
    return TRAP_DONE;
}

/* ---------------- IRQ mask helpers A07FCA28..A07FCAA4 (B: 272/189 callers) ----------------
 * irq_save/irq_restore use svc 4 to gain privilege in USR and then write the full control byte, so the mode is
 * preserved and only I/F change.  The plain enable/disable helpers have no svc (ignored in USR on the hardware);
 * here they always act (see vcpu.h). */
static void hle_irq_save(cpu_regs_t *r)
{
    uint32_t old = vcpu.cpsr;
    vcpu.cpsr = old | PSR_IF;
    r->r[0] = old & PSR_IF;
}

static void hle_irq_restore(cpu_regs_t *r)
{
    uint32_t c = ((vcpu.cpsr & ~PSR_IF) | r->r[0]) & 0xFF;
    if ((c & PSR_MODE) != (vcpu.cpsr & PSR_MODE)) vcpu_write_control(r, c);
    else vcpu.cpsr = c & (PSR_MODE | PSR_IF);
    vcpu_safe_point(r);
}

static void hle_irq_enable(cpu_regs_t *r) { vcpu.cpsr &= ~PSR_I; r->r[0] = vcpu_cpsr_full(r) & ~CPSR_T; vcpu_safe_point(r); }
static void hle_irq_disable(cpu_regs_t *r) { vcpu.cpsr |= PSR_I; r->r[0] = vcpu_cpsr_full(r) & ~CPSR_T; }
static void hle_fiq_enable(cpu_regs_t *r) { vcpu.cpsr &= ~PSR_F; r->r[0] = vcpu_cpsr_full(r) & ~CPSR_T; vcpu_safe_point(r); }
static void hle_fiq_disable(cpu_regs_t *r) { vcpu.cpsr |= PSR_F; r->r[0] = vcpu_cpsr_full(r) & ~CPSR_T; }

HLE_STUB("irq_save", hle_irq_save, 0);
HLE_STUB("irq_restore", hle_irq_restore, 0);
HLE_STUB("irq_enable", hle_irq_enable, 0);
HLE_STUB("irq_disable", hle_irq_disable, 0);
HLE_STUB("fiq_enable", hle_fiq_enable, 0);
HLE_STUB("fiq_disable", hle_fiq_disable, 0);

/* get_cpsr A00A33A4 (`mrs r0,cpsr`, 109 callers) / set_cpsr A00A33F4 (`msr cpsr_fsxc,r0`) */
static void hle_get_cpsr(cpu_regs_t *r) { r->r[0] = vcpu_cpsr_full(r) & ~CPSR_T; }
static void hle_set_cpsr(cpu_regs_t *r)
{
    uint32_t v = r->r[0];
    r->cpsr = (r->cpsr & ~0xF8000000u) | (v & 0xF8000000u);
    vcpu_write_control(r, v & 0xFF);
    vcpu_safe_point(r);
}
HLE_STUB("nu_get_cpsr", hle_get_cpsr, 0);
HLE_STUB("nu_set_cpsr", hle_set_cpsr, 0);

/* ---------------- WFI / idle veneers (§4.5) ----------------
 * ITCM 0x1404/0x1420 (drain WB + WFI), 0x1424 (WFI + SDRAM self-refresh), 0x1530(n-1) (sleep n TDMA frames,
 * returns frames slept - 1; the caller compensates its frame bookkeeping with ret+1).  Host: wait for any
 * pending IRQ (I may be 1, as on ARM926), bounded so a missing wake source cannot hang the idle loop. */
#define WFI_MAX_NS 50000000ull  /* bound only: vcpu_wait_event (irqdeliver.c) ends at timer deadlines and on IRQ kicks (M2-T2: was 1 ms) */
uint64_t vcpu_wfi_count;
uint64_t vcpu_wfi_kind[4];      /* power diagnostics (dev/pm.c EL71_PM_DIAG): wfi, wfi_deep, wfi_1404, wfi_frames */

static void hle_wfi(cpu_regs_t *r)
{
    vcpu_wfi_count++;
    vcpu_wfi_kind[0]++;
    vcpu_wfi(WFI_MAX_NS);
    vcpu_safe_point(r);
}
static void hle_wfi_frames(cpu_regs_t *r)
{
    vcpu_wfi_count++;
    vcpu_wfi_kind[3]++;
    vcpu_wfi(WFI_MAX_NS);
    r->r[0] = 0;   /* host tick keeps running during the wait: report no extra frames */
    vcpu_safe_point(r);
}
static void hle_wfi_deep(cpu_regs_t *r)
{
    vcpu_wfi_kind[(r->r[14] & ~0x3Fu) == 0xA054EC00u ? 2 : 1]++;
    vcpu_wfi_count++;
    vcpu_wfi(WFI_MAX_NS);
    vcpu_safe_point(r);
}
/* ITCM 0x45C (veneer A080609C, called by MODEMAN at boot): not WFI — a position-independent ARM helper (DMA channel
 * bookkeeping via tables A8D94B68/A8D94AF4 and ITCM veneers 0xBB8/0xBC0/0xBC8 with absolute literals).  M1-T5: run
 * it from its flash copy like any other ITCM code (regs untouched, lr = caller). */
static void hle_itcm_45c(cpu_regs_t *r)
{
    if (log_once(0x5643505534354300ull)) LOGD("vcpu", "ITCM 0x45C helper from lr=%08x: running the flash copy", r->r[14]);
    r->r[15] = itcm_exec_target(0x45C);
    r->cpsr &= ~CPSR_T;
}
HLE_STUB("wfi", hle_wfi, 0);
HLE_STUB("wfi_deep", hle_wfi_deep, 0);
HLE_STUB("wfi_1404", hle_wfi, 0);
HLE_STUB("wfi_frames", hle_wfi_frames, 0);
HLE_STUB("itcm_45c", hle_itcm_45c, 0);

/* registered from nucleus.c's init (device prio 1), after trap_init's placeholders */
void vcpu_init(void)
{
    trap_register_site_kind(SITE_MSR_CPSR, site_msr);
    trap_register_site_kind(SITE_MRS_CPSR, site_mrs);
}
