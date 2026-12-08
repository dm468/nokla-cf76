/* mmu.h — virtual CP15/CP14 of the ARM926EJ-S and the shadow MMU (DESIGN §2.3, §3.2; M1-T3).
 *
 * CP15 state lives in plain variables (cp15 below).  Three ways in, all ending in cp_access():
 *  - HLE accessor stubs A07FCF60..A07FD3A0 (patches/hle.tsv slots 64..132, names cp15_mrc_0_c1_c0_0 ...,
 *    r0 in/out) and dcache_inv_4k A07FB8A4 (slot 193, no-op);
 *  - image trap sites of kind SITE_CP (udf, orig MRC/MCR in the site table);
 *  - raw MRC/MCR p15/p14 that reach SIGILL (unpatched code, unit tests).
 * Values: MIDR 41069265, CTR 01DD20D2, TCMTR 00010001 (pmb887x-emu cpu/tcm model), SCTLR reset 00090078.
 * Caches: no-op (I-cache invalidate = __builtin___clear_cache on SRAM/SDRAM for code the firmware copies).
 * CP14 (opc1=7 = Jazelle JIDR/JOSCR/JMCR...): reads 0, writes ignored.  Test-and-clean (c7,c10,3 / c7,c14,3)
 * returns Z=1 ("all clean"); with Rd=pc it sets the guest NZCV.
 *
 * Shadow MMU: while SCTLR.M=0 the identity layout of mem.c is in force.  On SCTLR.M 0->1, TTBR write (M=1)
 * and TLB invalidate-all, mmu_sync_all() walks the guest L1 at TTBR (ARMv5: sections, coarse and fine L2 with
 * large/small/tiny pages) and makes the host process agree with it:
 *  - VM window AC000000..AD7FFFFF: every 4 KB page with a valid translation is mmap(MAP_FIXED|MAP_SHARED) from
 *    the SDRAM memfd at phys-A8000000 (or from the flash image if phys is in A0..A3, read-only); invalid pages
 *    are PROT_NONE;
 *  - flash A0..A3 and SDRAM A8 virtual pages whose phys differs from the virtual address (A06249D4: RAM page
 *    over a flash page) get the same per-page override and return to identity when the guest restores it;
 *  - everything else is identity in the host: it is only compared, mismatches are counted and logged.
 * TLB invalidate by MVA (A07FD184, c8,c7,1 / c8,c5,1 / c8,c6,1) re-syncs that one page.  A fault in the VM
 * window also re-walks the page (lazy sync) before it is reported as a guest data abort.
 * Prot from DACR (manager/client/none) and AP with SCTLR.S/R; firmware is treated as privileged: AP 1..3 = RW,
 * AP 0 = RO if S or R else none.  Executable whenever readable (no XN on v5). */
#pragma once
#include "el71.h"

typedef struct cp15_state {
    uint32_t sctlr, ttbr, dacr, dfsr, ifsr, far;
    uint32_t dlock, ilock, dtcm, itcm, tlblock, fcse, ctxid;
    uint32_t c15[8];           /* ARM926 test/debug registers (opc1 0/1/7, CRm 0/1): stored, read back */
    uint64_t n_tlb_all, n_tlb_mva, n_icache_all, n_icache_mva, n_dcache, n_other;
} cp15_state_t;
extern cp15_state_t cp15;

#define CP15_MIDR   0x41069265u
#define CP15_CTR    0x01DD20D2u
#define CP15_TCMTR  0x00010001u
#define SCTLR_RESET 0x00090078u
#define SCTLR_M     (1u << 0)
#define SCTLR_S     (1u << 8)
#define SCTLR_R     (1u << 9)
#define SCTLR_V     (1u << 13)

/* One coprocessor access.  cp = 14 or 15.  Read: returns the value (val ignored).  Write: val stored / acted
 * upon, returns 0.  *ok=false (if ok != NULL) for registers the model does not know (value 0 / ignored). */
uint32_t cp_access(unsigned cp, unsigned opc1, unsigned crn, unsigned crm, unsigned opc2, bool write, uint32_t val,
                   bool *ok);

/* c7,c0,4 / c7,c8,2 (wait for interrupt) from an MCR site calls this if set (vcpu/WFI owner, T4); else no-op */
extern void (*cp15_wfi_hook)(void);

/* Emulate an MRC/MCR instruction word on regs r (pc not advanced).  Returns false if insn is not MRC/MCR.
 * *modelled (optional) = false if the register is unknown to the model (read 0 / write ignored). */
bool cp_exec_insn(cpu_regs_t *r, uint32_t insn, bool *modelled);

/* ---- shadow MMU ---- */
/* Guest translation of va with the current CP15 state (ignores SCTLR.M).  Returns false if the walk faults.
 * prot = PROT_* the host should use; kind: 'S' section, 'L' large page, 'P' small page, 'T' tiny page. */
bool mmu_translate(uint32_t va, uint32_t *pa, int *prot, char *kind);
void mmu_sync_all(void);
void mmu_sync_page(uint32_t va);
/* Per-page host protection where the MMU overrides the layout of mem.c (VM window, remapped flash/SDRAM
 * pages); -1 = no override, mem.c's region record applies.  Used by mem_readable()/mem_writable(). */
int  mmu_host_prot(uint32_t addr);
/* dev/exthp.c: describe [base, base+size) (MB-aligned host memory outside the managed windows) as 1:1 sections in
 * the GUEST's L1 table (TTBR), so firmware code that walks its own page table to turn a buffer address into a
 * physical/DMA address (A054643C, used by the card driver A04DD3F0) finds a translation instead of SExit 8.
 * Only empty L1 entries are filled (a firmware mapping is never replaced).  No-op while SCTLR.M=0.
 * Returns the number of entries written; *conflicts (optional) = entries left alone because they were in use. */
unsigned mmu_guest_identity_sections(uint32_t base, uint32_t size, unsigned *conflicts);

/* Compare the guest page table with the process map: every valid guest translation must be served by the
 * host with the same data.  Overridden/VM pages are checked by an alias probe (write via phys, read via virt).
 * Logs a summary at lvl (and the per-range listing when verbose); returns the number of discrepancies. */
int  mmu_compare(int lvl, bool verbose);

typedef struct mmu_stats {
    unsigned vm_pages;         /* VM-window pages currently mapped */
    unsigned overrides;        /* flash/SDRAM pages currently remapped */
    unsigned syncs_all, syncs_page, maps, unmaps;
} mmu_stats_t;
void mmu_get_stats(mmu_stats_t *s);

/* Reset CP15 and the shadow MMU to power-on state (tests): SCTLR=reset, all overrides removed. */
void mmu_reset(void);
