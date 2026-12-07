/* trap.h — SIGSEGV/SIGILL/SIGBUS/SIGSYS(/SIGTRAP) handling for guest code (DESIGN §3.3, §4.4).
 *
 * Order for SIGSEGV (guest pc only; a fault with pc in the runner text is a runner bug -> die):
 *   1. pc < 0x2000 (exec in ITCM): itcm exec hooks, else redirect pc to the flash copy (A12DD5B8 / A12DE228).
 *   2. fault-range hooks (trap_register_fault): e.g. mmu.c for AC000000 window page-ins; return TRAP_RETRY.
 *   3. decode the load/store and run it through bus_read/bus_write (ITCM shadow, MMIO registry, memory).
 * SIGILL/SIGTRAP: udf (ARM E7F000F0|imm, Thumb DE00|imm8) -> udf handler for that imm, else HLE-SExit;
 *   other insns -> insn hooks (trap_register_insn, e.g. CP15 MRC/MCR in mmu.c), else log + stop.
 * SIGBUS: misaligned LDM/LDRD = data abort -> log + stop.
 * SIGSYS (seccomp on phone): svc executed from guest code = missed image patch -> log + treated like udf.
 * Handlers run on a 64 KB sigaltstack with SIGRTMIN blocked (no nesting). */
#pragma once
#include "el71.h"

enum { TRAP_UNHANDLED = 0, TRAP_DONE = 1, TRAP_RETRY = 2 };
/* TRAP_DONE: handler updated regs (incl. pc).  TRAP_RETRY: re-execute same insn (e.g. page mapped now). */

typedef int (*trap_fault_fn)(cpu_regs_t *r, uint32_t addr, bool is_exec);
typedef int (*trap_insn_fn)(cpu_regs_t *r, uint32_t insn, bool thumb);
typedef int (*trap_udf_fn)(cpu_regs_t *r, uint32_t imm, bool thumb);
typedef int (*trap_itcm_fn)(cpu_regs_t *r);   /* exec at an ITCM address; must set pc */

void trap_init(void);                     /* sigaltstack + handlers; call on thread F */
void trap_register_fault(uint32_t lo, uint32_t hi, trap_fault_fn fn);       /* [lo,hi) */
/* insn hook: matches (insn & mask) == val; ARM insns are 32-bit, Thumb 16-bit (thumb flag) */
void trap_register_insn(uint32_t mask, uint32_t val, bool thumb, trap_insn_fn fn, const char *name);
void trap_register_udf(uint32_t lo, uint32_t hi, trap_udf_fn fn, const char *name);   /* imm in [lo,hi] */
void trap_register_itcm_exec(uint32_t addr, trap_itcm_fn fn, const char *name);

/* Called when the guest hits an unrecoverable condition (unknown insn, SExit, bus error): logs state, then
 * stops the runner.  Returns true only if allow_continue and --sexit=warn: the caller skips the instruction.
 * Returns false if trap_fatal_hook took over (it may have rewritten r, e.g. pc). */
bool guest_fatal(cpu_regs_t *r, const char *what, bool allow_continue);

/* Test hook: if set, guest_fatal calls it instead of exiting (unit tests check that a stop happened and
 * redirect the guest, e.g. r->r[15] = HLE_SLOT_ADDR(HLE_SLOT_RET_HOST)). */
extern void (*trap_fatal_hook)(cpu_regs_t *r, const char *what);

/* ITCM exec redirect target for pc < 0x2000 (flash copy), 0 if outside the copied ranges */
uint32_t itcm_exec_target(uint32_t pc);

/* ---- trap-site table from mkimage (build/patches.bin): authoritative meaning of every udf in the image ----
 * The udf imm is only a hint; SIGILL handling looks the PC up here first.  Kinds/flags as in tools/mkimage.py. */
enum { SITE_SVC_NOP = 1, SITE_SVC_SEXIT = 2, SITE_SVC_4 = 3, SITE_SVC_SWI = 4, SITE_MRS_CPSR = 5, SITE_MSR_CPSR = 6,
       SITE_EXC = 7, SITE_CP = 8, SITE_NKINDS = 9 };
enum { SITEF_THUMB = 1, SITEF_COND = 2, SITEF_EXT = 4, SITEF_PATCHSCAN = 8, SITEF_DEAD = 16 };
typedef struct trap_site {
    uint32_t addr, orig, arg;   /* orig = original insn (ARM word / Thumb halfword); arg = svc number */
    uint16_t imm;
    uint8_t kind, flags;
} trap_site_t;
/* handler for all udf sites of one kind (e.g. T4: SITE_MSR_CPSR/SITE_MRS_CPSR, T3: SITE_CP).  ARM sites with
 * SITEF_COND are filtered by the trap layer: the handler only sees sites whose condition passed. */
typedef int (*trap_site_fn)(cpu_regs_t *r, const trap_site_t *site);
int  trap_load_sites(const char *patches_bin);          /* returns number of sites, -1 on error */
const trap_site_t *trap_site_find(uint32_t pc);
/* add sites found at start-up in code written by the flash mode (src/flashview.c); a site at an address already in
 * the table replaces it.  Returns the new total. */
int  trap_add_sites(const trap_site_t *add, unsigned n);
void trap_register_site_kind(int kind, trap_site_fn fn);
const char *trap_site_kind_name(int kind);
bool arm_cond_passed(uint32_t cond, uint32_t cpsr);

/* ---- PC counters (always on): kind x pc -> count; top-N dumped at exit ---- */
/* --seccomp (phone): syscalls from guest ranges -> SIGSYS -> guest_fatal "missed svc"; 0 = installed, -1 = errno
 * (qemu-arm: ENOSYS).  Irreversible for the process. */
int trap_install_seccomp(void);
extern volatile unsigned trap_sys_count;   /* SIGSYS (seccomp) hits: guest svc missed by mkimage */
enum { TK_MMIO, TK_ITCM_DATA, TK_ITCM_EXEC, TK_UDF, TK_INSN, TK_SYS, TK_FAULTHOOK, TK_HLE, TK_NKINDS };
void pc_count(int kind, uint32_t pc);
void pc_count_addr(int kind, uint32_t pc, uint32_t addr);   /* addr = last data address (shown in the dump) */
void pc_counters_dump(int n);
uint64_t trap_total(int kind);
