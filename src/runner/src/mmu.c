/* mmu.c — virtual CP15/CP14 + shadow MMU (mmu.h, DESIGN §2.3, M1-T3). */
#define _GNU_SOURCE
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <sys/mman.h>
#include "mmu.h"
#include "exthp.h"
#include "mem.h"
#include "hle.h"
#include "trap.h"
#include "dev.h"
#include "log.h"

cp15_state_t cp15;
void (*cp15_wfi_hook)(void);           /* set by vcpu/nucleus (T4): c7,c0,4 / c7,c8,2 = wait for interrupt */
int flash_page_prot(uint32_t va) __attribute__((weak));   /* dev/flash.c */

/* ---------------------------------------------------------------------------------------------------------------
 * Shadow MMU page state.  Managed virtual windows (per-page host state, 0 = default mapping of mem.c):
 *   VM window AC000000..AD7FFFFF (default PROT_NONE), flash A0000000..A3FFFFFF (default image RX),
 *   SDRAM A8000000..A8FFFFFF (default memfd identity RWX).
 * Entry != 0: (phys & ~0xFFF) | prot << 1 | 1 — the page is mmap'ed from the backing of phys.
 * ------------------------------------------------------------------------------------------------------------- */
#define PG 4096u
#define NVM (VMWIN_SIZE / PG)
#define NFL (FLASH_SIZE / PG)
#define NSD (SDRAM_SIZE / PG)
static uint32_t vm_cur[NVM], fl_cur[NFL], sd_cur[NSD];
static mmu_stats_t st;
static bool compared_once;
#define ENC(pa, prot) (((pa) & ~0xFFFu) | ((uint32_t)(prot) << 1) | 1u)
#define ENC_PROT(e) ((int)(((e) >> 1) & 7))
#define ENC_PA(e) ((e) & ~0xFFFu)

static uint32_t *cur_slot(uint32_t va)
{
    if (va - VMWIN_BASE < VMWIN_SIZE) return &vm_cur[(va - VMWIN_BASE) / PG];
    if (va - FLASH_BASE < FLASH_SIZE) return &fl_cur[(va - FLASH_BASE) / PG];
    if (va - SDRAM_BASE < SDRAM_SIZE) return &sd_cur[(va - SDRAM_BASE) / PG];
    return NULL;
}

int mmu_host_prot(uint32_t addr)
{
    if (addr - VMWIN_BASE < VMWIN_SIZE) {
        uint32_t e = vm_cur[(addr - VMWIN_BASE) / PG];
        return e ? ENC_PROT(e) : PROT_NONE;
    }
    uint32_t *c = cur_slot(addr);
    return c && *c ? ENC_PROT(*c) : -1;
}

/* host pointer for a guest PHYSICAL address the host keeps identity-mapped (page tables live in SRAM) */
static void *pptr(uint32_t pa, unsigned len)
{
    if (pa >= 0x00800000u && pa + len <= 0x00818000u) pa = pa - 0x00800000u + SRAM_BASE;   /* SRAM real address */
    if (pa >= SRAM_BASE && pa + len <= SRAM_BASE + SRAM_SIZE) return (void *)(uintptr_t)pa;
    if (pa - SDRAM_BASE < SDRAM_SIZE && pa + len <= SDRAM_BASE + SDRAM_SIZE) return (void *)(uintptr_t)pa;
    if (pa - FLASH_BASE < mem_flash_len && pa + len <= FLASH_BASE + mem_flash_len) return (void *)(uintptr_t)pa;
    if (pa < lowshadow_limit && pa + len <= lowshadow_limit) return itcm_shadow + pa;
    if (pa >= DTCM_BASE && pa + len <= DTCM_BASE + DTCM_SIZE) return (void *)(uintptr_t)pa;
    return NULL;
}

static bool rd_phys32(uint32_t pa, uint32_t *v)
{
    uint32_t *p = pptr(pa & ~3u, 4);
    if (!p) {
        if (log_once(0x4D4D550000000000ull | pa)) LOGW("mmu", "page-table read at phys %08x: not host memory", pa);
        return false;
    }
    *v = *p;
    return true;
}

/* ---- guest translation (ARMv5 / ARM926EJ-S) ---- */
static int ap_prot(unsigned ap)
{
    if (ap) return PROT_READ | PROT_WRITE | PROT_EXEC;                       /* firmware = privileged */
    return (cp15.sctlr & (SCTLR_S | SCTLR_R)) ? PROT_READ | PROT_EXEC : PROT_NONE;
}

static int dom_prot(unsigned dom, unsigned ap)
{
    switch ((cp15.dacr >> (2 * dom)) & 3) {
    case 1: return ap_prot(ap);                                              /* client */
    case 3: return PROT_READ | PROT_WRITE | PROT_EXEC;                       /* manager */
    default: return PROT_NONE;                                               /* no access / reserved */
    }
}

/* walk for one 1-KB granule; returns false on translation fault */
static bool walk(uint32_t va, uint32_t *pa, int *prot, char *kind, uint32_t *desc)
{
    if (va < 0x02000000u) va |= cp15.fcse & 0xFE000000u;
    uint32_t l1, l2, l2a;
    if (!rd_phys32((cp15.ttbr & 0xFFFFC000u) | ((va >> 20) << 2), &l1)) return false;
    unsigned dom = (l1 >> 5) & 15;
    switch (l1 & 3) {
    case 0: return false;
    case 2:
        *pa = (l1 & 0xFFF00000u) | (va & 0x000FFFFFu);
        *prot = dom_prot(dom, (l1 >> 10) & 3);
        *kind = 'S';
        if (desc) *desc = l1;
        return true;
    case 1: l2a = (l1 & 0xFFFFFC00u) | ((va >> 10) & 0x3FCu); break;          /* coarse: 256 x 4 KB */
    default: l2a = (l1 & 0xFFFFF000u) | ((va >> 8) & 0xFFCu); break;         /* fine: 1024 x 1 KB */
    }
    if (!rd_phys32(l2a, &l2)) return false;
    if (desc) *desc = l2;
    switch (l2 & 3) {
    case 0: return false;
    case 1:
        *pa = (l2 & 0xFFFF0000u) | (va & 0xFFFFu);
        *prot = dom_prot(dom, (l2 >> (4 + 2 * ((va >> 14) & 3))) & 3);
        *kind = 'L';
        return true;
    case 2:
        *pa = (l2 & 0xFFFFF000u) | (va & 0xFFFu);
        *prot = dom_prot(dom, (l2 >> (4 + 2 * ((va >> 10) & 3))) & 3);
        *kind = 'P';
        return true;
    default:
        if ((l1 & 3) == 1) {                     /* tiny page in a coarse table: not valid on ARMv5 */
            if (log_once(0x4D4D560000000000ull | l2a)) LOGW("mmu", "tiny descriptor %08x in coarse table at %08x", l2, l2a);
            return false;
        }
        *pa = (l2 & 0xFFFFFC00u) | (va & 0x3FFu);
        *prot = dom_prot(dom, (l2 >> 4) & 3);
        *kind = 'T';
        return true;
    }
}

/* 4-KB host page: union of the four 1-KB granules (subpage APs / tiny pages); pa = phys of the page start */
static bool translate_page(uint32_t va, uint32_t *pa, int *prot, char *kind)
{
    va &= ~0xFFFu;
    uint32_t p0;
    int pr = 0;
    char k = 0;
    bool any = false, mixed = false;
    for (unsigned i = 0; i < 4; i++) {
        uint32_t p;
        int q;
        char kk;
        if (!walk(va + i * 1024, &p, &q, &kk, NULL)) { if (any) mixed = true; continue; }
        if (!any) { p0 = p - i * 1024; k = kk; pr = q; any = true; continue; }
        if (p != p0 + i * 1024 || q != pr) mixed = true;
        pr |= q;
    }
    if (!any) return false;
    if (mixed && log_once(0x4D4D570000000000ull | va))
        LOGW("mmu", "page %08x: 1-KB granules differ (subpage AP / tiny pages / partial fault); host uses one 4-KB page", va);
    *pa = p0;
    *prot = pr;
    *kind = k;
    return true;
}

bool mmu_translate(uint32_t va, uint32_t *pa, int *prot, char *kind)
{
    char k;
    uint32_t desc;
    if (!walk(va, pa, prot, &k, &desc)) return false;
    if (kind) *kind = k;
    return true;
}

/* ---- host side ---- */
static bool backing(uint32_t pa, int *fd, uint32_t *off, bool *ro)
{
    if (pa - SDRAM_BASE < SDRAM_SIZE) { *fd = mem_sdram_fd; *off = pa - SDRAM_BASE; *ro = false; return *fd >= 0; }
    if (pa - FLASH_BASE < mem_flash_len) { *fd = mem_flash_fd; *off = pa - FLASH_BASE; *ro = true; return *fd >= 0; }
    return false;
}

/* what the host page at va should be with the current guest state (0 = mem.c default) */
static uint32_t want(uint32_t va)
{
    if (!(cp15.sctlr & SCTLR_M)) return 0;
    uint32_t pa;
    int prot;
    char k;
    if (!translate_page(va, &pa, &prot, &k)) return 0;
    bool vm = va - VMWIN_BASE < VMWIN_SIZE;
    if (!vm && pa == va) return 0;
    if (!vm && prot == PROT_NONE) return 0;
    int fd;
    uint32_t off;
    bool ro;
    if (!backing(pa, &fd, &off, &ro)) {
        /* the static table maps the VM window 1:1 (phys AC.., no memory there) until the VM manager remaps it */
        if (!(vm && pa == va) && log_once(0x4D4D580000000000ull | va >> 20))
            LOGW("mmu", "guest maps %08x -> phys %08x: no host backing for that phys, page left %s (logged once per MB)",
                 va, pa, vm ? "unmapped" : "identity");
        return 0;
    }
    if (prot == PROT_NONE) return 0;
    if (ro) prot &= ~PROT_WRITE;
    return ENC(pa, prot);
}

static void apply(uint32_t va, uint32_t *slot, uint32_t e)
{
    va &= ~0xFFFu;
    uint32_t old = *slot;
    void *p;
    if (e) {
        int fd = -1;
        uint32_t off = 0;
        bool ro;
        backing(ENC_PA(e), &fd, &off, &ro);
        p = mmap((void *)(uintptr_t)va, PG, ENC_PROT(e), MAP_SHARED | MAP_FIXED, fd, off);
    } else if (va - VMWIN_BASE < VMWIN_SIZE) {
        p = mmap((void *)(uintptr_t)va, PG, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0);
    } else if (va - FLASH_BASE < FLASH_SIZE) {
        if (va - FLASH_BASE < mem_flash_len)
            p = mmap((void *)(uintptr_t)va, PG, flash_page_prot ? flash_page_prot(va) : PROT_READ | PROT_EXEC,
                     MAP_SHARED | MAP_FIXED, mem_flash_fd, va - FLASH_BASE);   /* PROT_NONE in CFI command mode (T7) */
        else
            p = mmap((void *)(uintptr_t)va, PG, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED | MAP_NORESERVE, -1, 0);
    } else {
        p = mmap((void *)(uintptr_t)va, PG, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_SHARED | MAP_FIXED, mem_sdram_fd,
                 va - SDRAM_BASE);
    }
    if (p != (void *)(uintptr_t)va) die("mmu: mmap page %08x (enc %08x): %s", va, e, strerror(errno));
    bool vm = va - VMWIN_BASE < VMWIN_SIZE;
    if (vm) st.vm_pages += (e != 0) - (old != 0);
    else st.overrides += (e != 0) - (old != 0);
    if (e) st.maps++;
    else st.unmaps++;
    *slot = e;
    LOGT("mmu", "page %08x -> %s%08x prot=%d", va, e ? "phys " : "default ", e ? ENC_PA(e) : 0, e ? ENC_PROT(e) : -1);
}

static void sync_one(uint32_t va)
{
    uint32_t *slot = cur_slot(va);
    if (!slot) return;
    uint32_t e = want(va);
    if (e != *slot) apply(va, slot, e);
}

void mmu_sync_page(uint32_t va)
{
    st.syncs_page++;
    sync_one(va & ~0xFFFu);
}

static void sync_range(uint32_t base, uint32_t size)
{
    for (uint32_t off = 0; off < size; off += PG) sync_one(base + off);
}

void mmu_sync_all(void)
{
    st.syncs_all++;
    unsigned vm0 = st.vm_pages, ov0 = st.overrides, maps0 = st.maps, un0 = st.unmaps;
    sync_range(VMWIN_BASE, VMWIN_SIZE);
    sync_range(FLASH_BASE, FLASH_SIZE);
    sync_range(SDRAM_BASE, SDRAM_SIZE);
    log_msg(st.syncs_all <= 8 ? LOG_INFO : LOG_DBG, "mmu",
            "sync all (M=%u TTBR=%08x DACR=%08x): VM pages %u -> %u, overrides %u -> %u (+%u/-%u)",
            cp15.sctlr & SCTLR_M, cp15.ttbr, cp15.dacr, vm0, st.vm_pages, ov0, st.overrides, st.maps - maps0,
            st.unmaps - un0);
    if ((cp15.sctlr & SCTLR_M) && !compared_once) {
        compared_once = true;
        mmu_compare(LOG_INFO, log_level >= LOG_DBG);
    }
}

void mmu_get_stats(mmu_stats_t *s) { *s = st; }

unsigned mmu_guest_identity_sections(uint32_t base, uint32_t size, unsigned *conflicts)
{
    unsigned n = 0, busy = 0;
    if (conflicts) *conflicts = 0;
    if (!(cp15.sctlr & SCTLR_M) || !size) return 0;
    uint32_t tbl = cp15.ttbr & 0xFFFFC000u, sd = 0;
    /* attributes (AP, domain, C/B) of the SDRAM section at A8000000 when it is one; else AP=3, domain 0, C+B */
    uint32_t tmpl = rd_phys32(tbl | (SDRAM_BASE >> 20) << 2, &sd) && (sd & 3) == 2 ? (sd & 0x000FFFFCu) | 2u : 0xC1Eu;
    for (uint32_t mb = base >> 20, last = (base + size - 1) >> 20; mb <= last; mb++) {
        uint32_t *p = pptr(tbl | mb << 2, 4), want_d = mb << 20 | tmpl;
        if (!p) return n;
        if (*p == want_d) continue;
        if (*p & 3) {
            if ((*p & 0xFFF00003u) != (want_d & 0xFFF00003u)) busy++;   /* the firmware uses this MB: keep it */
            continue;
        }
        *p = want_d;
        n++;
    }
    if (conflicts) *conflicts = busy;
    return n;
}

/* ---- guest table vs process map ---- */
static bool host_identity_serves(uint32_t va, uint32_t pa)
{
    if (va < DTCM_BASE + DTCM_SIZE) return pa == va;
    if (va >= SRAM_BASE && va < SRAM_BASE + SRAM_SIZE)
        return pa == va || (pa >= SRAM_BASE && pa < 0x01000000u && ((pa - va) & 0x1FFFFu) == 0);
    if (va >> 20 == BROM_BASE >> 20) return pa >> 20 == BROM_BASE >> 20;
    if (va - FLASH_ALIAS < FLASH_SIZE) return pa == va - (FLASH_ALIAS - FLASH_BASE);
    if (va - A9_BASE < 0x00100000u) return pa == va;
    if (va >> 20 == 0xC00) return pa == va;
    if (va >= 0xF0000000u && va < 0xF8000000u) return pa == va;
    if (va >= 0xF8000000u) return pa == va || pa == va - 0x08000000u;
    if (exthp_owns(va)) return pa == va;                       /* ext-heap windows: 1:1 sections (dev/exthp.c) */
    return false;
}

static unsigned cmp_placeholder;
/* returns 0 ok, 1 discrepancy; *why for logs */
static int check_page(uint32_t va, bool valid, uint32_t pa, int prot, const char **why)
{
    uint32_t *slot = cur_slot(va);
    if (!slot) {
        if (!valid) { *why = "unmapped"; return 0; }
        *why = "identity";
        return host_identity_serves(va, pa) ? 0 : (*why = "NO HOST MAPPING FOR THIS TRANSLATION", 1);
    }
    uint32_t e = want(va);
    if (e != *slot) { *why = "STALE (host page differs from guest PTE)"; return 1; }
    if (!e) {
        if (!valid || prot == PROT_NONE) { *why = "unmapped"; return 0; }
        if (pa == va && va - VMWIN_BASE < VMWIN_SIZE) {
            cmp_placeholder++;
            *why = "VM placeholder 1:1 (phys has no memory on the PMB8876 either), left unmapped";
            return 0;
        }
        *why = "identity";
        return pa == va ? 0 : (*why = "NO BACKING", 1);
    }
    /* overridden / VM page: prove that virt aliases phys */
    if (!(ENC_PROT(e) & PROT_READ)) { *why = "mapped, no read access"; return 0; }
    volatile uint32_t *pv = (volatile uint32_t *)(uintptr_t)va;
    volatile uint32_t *pp = pptr(ENC_PA(e), 4);
    if (!pp) { *why = "phys not host memory"; return 1; }
    if (ENC_PA(e) - SDRAM_BASE < SDRAM_SIZE) {
        uint32_t o = *pp;
        *pp = o ^ 0x5AA5C33Cu;
        bool ok = *pv == (o ^ 0x5AA5C33Cu);
        *pp = o;
        *why = ok ? "memfd alias ok" : "ALIAS PROBE FAILED";
        return !ok;
    }
    bool ok = !memcmp((const void *)pv, (const void *)pp, 64);
    *why = ok ? "flash alias ok" : "FLASH CONTENT DIFFERS";
    return !ok;
}

int mmu_compare(int lvl, bool verbose)
{
    if (!(cp15.sctlr & SCTLR_M)) {
        log_msg(lvl, "mmu", "compare: MMU off (identity layout), nothing to compare");
        return 0;
    }
    unsigned bad = 0, valid_pages = 0, vm_ok = 0, ident = 0;
    cmp_placeholder = 0;
    /* run accumulator for the listing */
    uint32_t r_va = 0, r_end = 0, r_delta = 0;
    int r_prot = -1, r_bad = 0;
    char r_kind = 0;
    const char *r_why = NULL;
#define FLUSH_RUN()                                                                                          \
    do {                                                                                                     \
        if (r_why && (verbose || r_bad))                                                                     \
            log_msg(r_bad ? LOG_ERR : lvl, "mmu", "  %08x-%08x -> %08x %c prot=%c%c%c %s", r_va, r_end - 1,     \
                    r_va + r_delta, r_kind ? r_kind : '-', (r_prot & PROT_READ) ? 'r' : '-',                 \
                    (r_prot & PROT_WRITE) ? 'w' : '-', (r_prot & PROT_EXEC) ? 'x' : '-', r_why);             \
        r_why = NULL;                                                                                        \
    } while (0)
    if (verbose) log_msg(lvl, "mmu", "guest page table (TTBR %08x) vs process map:", cp15.ttbr);
    for (uint32_t mb = 0; mb < 4096; mb++) {
        uint32_t base = mb << 20, l1 = 0;
        rd_phys32((cp15.ttbr & 0xFFFFC000u) | (mb << 2), &l1);
        bool managed = cur_slot(base) != NULL;
        if ((l1 & 3) == 0 && !managed) { FLUSH_RUN(); continue; }
        uint32_t step = ((l1 & 3) == 2 && !managed) ? 0x100000u : PG;
        for (uint32_t off = 0; off < 0x100000u; off += step) {
            uint32_t va = base + off, pa = 0;
            int prot = 0;
            char kind = 0;
            bool valid = step == PG ? translate_page(va, &pa, &prot, &kind) : walk(va, &pa, &prot, &kind, NULL);
            const char *why;
            int b = check_page(va, valid, pa, prot, &why);
            unsigned npages = step / PG;
            if (valid) valid_pages += npages;
            bad += b;
            if (!b && valid && cur_slot(va) && *cur_slot(va)) vm_ok += npages;
            else if (!b && valid && !(pa == va && va - VMWIN_BASE < VMWIN_SIZE)) ident += npages;
            if (!valid && !b) { FLUSH_RUN(); continue; }
            uint32_t delta = pa - va;
            if (r_why && r_end == va && r_delta == delta && r_prot == prot && r_kind == kind && r_bad == b &&
                !strcmp(r_why, why)) {
                r_end = va + step;
                continue;
            }
            FLUSH_RUN();
            r_va = va; r_end = va + step; r_delta = delta; r_prot = prot; r_kind = kind; r_bad = b; r_why = why;
        }
    }
    FLUSH_RUN();
#undef FLUSH_RUN
    log_msg(bad ? LOG_ERR : lvl, "mmu",
            "compare guest table vs process map: %u valid guest pages (%u identity, %u remapped/VM verified by alias "
            "probe, %u VM-window 1:1 placeholders), %u discrepancies",
            valid_pages, ident, vm_ok, cmp_placeholder, bad);
    return (int)bad;
}

/* ---------------------------------------------------------------------------------------------------------------
 * CP15 / CP14 registers
 * ------------------------------------------------------------------------------------------------------------- */
static void icache_flush_all(void)
{
    __builtin___clear_cache((char *)SRAM_BASE, (char *)SRAM_BASE + SRAM_SIZE);
    __builtin___clear_cache((char *)SDRAM_BASE, (char *)SDRAM_BASE + SDRAM_SIZE);
    for (int i = 0; i < EXTHP_NAR; i++)
        if (exthp_sz[i]) __builtin___clear_cache((char *)exthp_lo[i], (char *)exthp_lo[i] + exthp_sz[i]);
}

static uint64_t n_icache_mva_ext, n_icache_mva_skip;   /* diagnostics: by-MVA flushes inside the ext heap / skipped */
static void icache_flush_mva(uint32_t mva)
{
    mva &= ~31u;
    if (exthp_owns(mva)) n_icache_mva_ext++;
    if (!mem_readable(mva, 32)) n_icache_mva_skip++;
    if (mem_readable(mva, 32)) __builtin___clear_cache((char *)(uintptr_t)mva, (char *)(uintptr_t)mva + 32);
}

static unsigned c15_index(unsigned opc1, unsigned crm)
{
    return (opc1 == 7 ? 4 : opc1 == 1 ? 2 : 0) + (crm & 1);
}

/* debug: EL71_MMU_WATCH=PAGE (hex): log the guest call chain at every TLB invalidate of that VM page */
static cpu_regs_t *watch_regs;
static void watch_page(uint32_t va)
{
    static int init; static uint32_t w;
    if (!init) { const char *e = getenv("EL71_MMU_WATCH"); w = e ? (uint32_t)strtoul(e, NULL, 16) & ~0xFFFu : 0; init = 1; }
    if (!w || (va & ~0xFFFu) != w || !watch_regs) return;
    cpu_regs_t *r = watch_regs;
    char b[1200]; int k = 0;
    for (int i = 0; i < 160 && k < (int)sizeof b - 12; i++) {
        uint32_t a = r->r[13] + 4 * i, v;
        if (!mem_readable(a, 4)) break;
        v = *(volatile uint32_t *)(uintptr_t)a;
        if (v - 0xA0000000u < 0x02000000u) k += snprintf(b + k, sizeof b - k, " %08x", v);
    }
    LOGI("mmu", "WATCH tlb inval %08x pc=%08x lr=%08x r0=%08x sp=%08x code on stack:%s", va, r->r[15], r->r[14], r->r[0],
         r->r[13], b);
}

uint32_t cp_access(unsigned cp, unsigned opc1, unsigned crn, unsigned crm, unsigned opc2, bool write, uint32_t val,
                   bool *ok)
{
    if (ok) *ok = true;
    if (cp == 14) {                                    /* opc1 7: Jazelle JIDR/JOSCR/JMCR...: absent */
        if (opc1 != 7 && ok) *ok = false;
        if (write && log_once(0x4D50310000000000ull | crn << 8 | opc1))
            LOGD("mmu", "CP14 write p14,%u,c%u,c%u,%u <- %08x ignored", opc1, crn, crm, opc2, val);
        return 0;
    }
    if (cp != 15) { if (ok) *ok = false; return 0; }
    if (crn == 15) {                                   /* ARM926 test/debug/cache-debug: store, read back */
        uint32_t *p = &cp15.c15[c15_index(opc1, crm)];
        if (write) { *p = val; return 0; }
        return *p;
    }
    if (opc1 != 0) { if (ok) *ok = false; return 0; }
    if (!write) {
        switch (crn) {
        case 0: return opc2 == 1 ? CP15_CTR : opc2 == 2 ? CP15_TCMTR : CP15_MIDR;
        case 1: return cp15.sctlr;
        case 2: return cp15.ttbr;
        case 3: return cp15.dacr;
        case 5: return opc2 ? cp15.ifsr : cp15.dfsr;
        case 6: return cp15.far;
        case 7:
            if (crm == 10 && opc2 == 3) { cp15.n_dcache++; return 1u << 30; }   /* test and clean D: all clean */
            if (crm == 14 && opc2 == 3) { cp15.n_dcache++; return 1u << 30; }   /* test, clean and invalidate */
            break;
        case 9:
            if (crm == 0) return opc2 ? cp15.ilock : cp15.dlock;
            if (crm == 1) return opc2 ? cp15.itcm : cp15.dtcm;
            break;
        case 10: return cp15.tlblock;
        case 13: return opc2 ? cp15.ctxid : cp15.fcse;
        }
        if (ok) *ok = false;
        cp15.n_other++;
        return 0;
    }
    switch (crn) {
    case 1: {
        uint32_t old = cp15.sctlr;
        cp15.sctlr = val;
        if (old != val)
            LOGI("mmu", "SCTLR %08x -> %08x (M=%u A=%u C=%u I=%u V=%u S=%u R=%u)", old, val, val & 1, val >> 1 & 1,
                 val >> 2 & 1, val >> 12 & 1, val >> 13 & 1, val >> 8 & 1, val >> 9 & 1);
        if (val & SCTLR_V) LOGW("mmu", "SCTLR.V=1 (high vectors): not modelled, exceptions are host signals anyway");
        /* MMU off after it was on = the firmware re-runs its boot code in-process (warm restart; user crash
         * 2026-12-11 23:28 ended in a DSP-driver SExit during that re-init).  Log who did it, for the report. */
        if ((old & SCTLR_M) && !(val & SCTLR_M)) {
            LOGW("mmu", "firmware switches the MMU off: in-process restart (warm reset) follows; caller state:");
            if (watch_regs) log_guest_state(LOG_WARN, "mmu", watch_regs);
        }
        if (((old ^ val) & SCTLR_M) || ((val & SCTLR_M) && ((old ^ val) & (SCTLR_S | SCTLR_R)))) mmu_sync_all();
        return 0;
    }
    case 2:
        cp15.ttbr = val;
        LOGI("mmu", "TTBR <- %08x", val);
        if (cp15.sctlr & SCTLR_M) mmu_sync_all();
        return 0;
    case 3:
        if (cp15.dacr != val) LOGI("mmu", "DACR <- %08x", val);
        cp15.dacr = val;
        if (cp15.sctlr & SCTLR_M) mmu_sync_all();
        return 0;
    case 5: if (opc2) cp15.ifsr = val; else cp15.dfsr = val; return 0;
    case 6: cp15.far = val; return 0;
    case 7:
        switch (crm) {
        case 0: case 8:                                   /* c7,c0,4 / c7,c8,2: wait for interrupt */
            if (opc2 == 4 || (crm == 8 && opc2 == 2)) { if (cp15_wfi_hook) cp15_wfi_hook(); return 0; }
            break;
        case 5:                                           /* I-cache */
            if (opc2 == 0) { cp15.n_icache_all++; icache_flush_all(); return 0; }
            if (opc2 == 1) { cp15.n_icache_mva++; icache_flush_mva(val); return 0; }
            if (opc2 == 4 || opc2 == 6 || opc2 == 7 || opc2 == 2) { cp15.n_icache_mva++; return 0; }  /* flush prefetch, BTB */
            break;
        case 7:
            if (opc2 == 0) { cp15.n_icache_all++; icache_flush_all(); return 0; }
            break;
        case 10:
            if (opc2 == 4) { __sync_synchronize(); return 0; }                  /* drain write buffer */
            /* fall through */
        case 6: case 13: case 14:
            cp15.n_dcache++;                                                  /* D-cache clean/invalidate: coherent */
            return 0;
        }
        break;
    case 8:                                               /* TLB: c8,c7 unified, c8,c5 I, c8,c6 D */
        if (crm == 5 || crm == 6 || crm == 7) {
            if (opc2 == 0) { cp15.n_tlb_all++; if (cp15.sctlr & SCTLR_M) mmu_sync_all(); return 0; }
            if (opc2 == 1) { cp15.n_tlb_mva++; watch_page(val); if (cp15.sctlr & SCTLR_M) mmu_sync_page(val); return 0; }
        }
        break;
    case 9:
        if (crm == 0) { if (opc2) cp15.ilock = val; else cp15.dlock = val; return 0; }
        if (crm == 1) {
            uint32_t base = val & 0xFFFFF000u, want_base = opc2 ? ITCM_BASE : DTCM_BASE;
            if (opc2) cp15.itcm = val; else cp15.dtcm = val;
            LOGI("mmu", "%s region <- %08x (base %08x, size code %u, %s)", opc2 ? "ITCM" : "DTCM", val, base,
                 (val >> 2) & 31, (val & 1) ? "enabled" : "disabled");
            if ((val & 1) && base != want_base)
                LOGW("mmu", "%s enabled at %08x, the host models it at %08x", opc2 ? "ITCM" : "DTCM", base, want_base);
            return 0;
        }
        break;
    case 10: cp15.tlblock = val; return 0;
    case 13:
        if (opc2 == 0) {
            if (val & 0xFE000000u) LOGE("mmu", "FCSE PID <- %08x: fast context switch is not supported by the host map", val);
            cp15.fcse = val & 0xFE000000u;
            if (cp15.sctlr & SCTLR_M) mmu_sync_all();
        } else cp15.ctxid = val;
        return 0;
    }
    cp15.n_other++;
    if (ok) *ok = false;
    return 0;
}

bool cp_exec_insn(cpu_regs_t *r, uint32_t insn, bool *modelled)
{
    if ((insn & 0x0F000010u) != 0x0E000010u) return false;
    unsigned cp = (insn >> 8) & 15, opc1 = (insn >> 21) & 7, crn = (insn >> 16) & 15, crm = insn & 15,
             opc2 = (insn >> 5) & 7, rd = (insn >> 12) & 15;
    bool rd_op = insn & (1u << 20), ok;
    watch_regs = r;
    if (rd_op) {
        uint32_t v = cp_access(cp, opc1, crn, crm, opc2, false, 0, &ok);
        if (rd == 15) r->cpsr = (r->cpsr & 0x0FFFFFFFu) | (v & 0xF0000000u);
        else r->r[rd] = v;
    } else {
        uint32_t v = rd == 15 ? r->r[15] + 8 : r->r[rd];
        cp_access(cp, opc1, crn, crm, opc2, true, v, &ok);
    }
    if (modelled) *modelled = ok;
    if (!ok && !modelled && log_once(0x4D50320000000000ull | (insn & 0x00FF0FFFu)))
        LOGW("mmu", "unmodelled %s p%u,%u,c%u,c%u,%u at pc=%08x (read 0 / write ignored)", rd_op ? "MRC" : "MCR", cp,
             opc1, crn, crm, opc2, r->r[15]);
    return true;
}

/* ---- entry points: HLE accessor stubs, image trap sites, raw MRC/MCR ---- */
static void cp_stub(cpu_regs_t *r, unsigned cp, unsigned opc1, unsigned crn, unsigned crm, unsigned opc2, bool wr)
{
    bool ok;
    watch_regs = r;
    if (wr) cp_access(cp, opc1, crn, crm, opc2, true, r->r[0], &ok);
    else r->r[0] = cp_access(cp, opc1, crn, crm, opc2, false, 0, &ok);
    if (!ok && log_once(0x4D50330000000000ull | cp << 16 | opc1 << 12 | crn << 8 | crm << 4 | opc2))
        LOGW("mmu", "unmodelled CP accessor p%u,%u,c%u,c%u,%u %s (lr=%08x)", cp, opc1, crn, crm, opc2, wr ? "write" : "read",
             r->r[14]);
}

/* one stub per accessor of patches/hle.tsv (slots 64..132), name = cp<cp>_<mrc|mcr>_<opc1>_c<CRn>_c<CRm>_<opc2> */
#define CPACC(cp, op, o1, n, m, o2)                                                                            \
    static void HLE_CAT(cpacc_, __LINE__)(cpu_regs_t * r) { cp_stub(r, cp, o1, n, m, o2, #op[1] == 'c'); }      \
    HLE_STUB("cp" #cp "_" #op "_" #o1 "_c" #n "_c" #m "_" #o2, HLE_CAT(cpacc_, __LINE__), 0);
CPACC(15, mrc, 0, 0, 0, 0)
CPACC(15, mrc, 0, 0, 0, 1)
CPACC(15, mrc, 0, 0, 0, 2)
CPACC(15, mrc, 0, 1, 0, 0)
CPACC(15, mcr, 0, 1, 0, 0)
CPACC(15, mrc, 0, 2, 0, 0)
CPACC(15, mcr, 0, 2, 0, 0)
CPACC(15, mrc, 0, 3, 0, 0)
CPACC(15, mcr, 0, 3, 0, 0)
CPACC(15, mrc, 0, 5, 0, 0)
CPACC(15, mcr, 0, 5, 0, 0)
CPACC(15, mrc, 0, 5, 0, 1)
CPACC(15, mcr, 0, 5, 0, 1)
CPACC(15, mrc, 0, 6, 0, 0)
CPACC(15, mcr, 0, 6, 0, 0)
CPACC(15, mcr, 0, 7, 7, 0)
CPACC(15, mcr, 0, 7, 5, 0)
CPACC(15, mcr, 0, 7, 5, 1)
CPACC(15, mcr, 0, 7, 5, 2)
CPACC(15, mcr, 0, 7, 13, 1)
CPACC(15, mcr, 0, 7, 6, 0)
CPACC(15, mcr, 0, 7, 6, 1)
CPACC(15, mcr, 0, 7, 6, 2)
CPACC(15, mcr, 0, 7, 10, 2)
CPACC(15, mcr, 0, 7, 14, 1)
CPACC(15, mcr, 0, 7, 14, 2)
CPACC(15, mrc, 0, 7, 10, 3)
CPACC(15, mrc, 0, 7, 14, 3)
CPACC(15, mcr, 0, 7, 10, 4)
CPACC(15, mcr, 0, 8, 7, 0)
CPACC(15, mcr, 0, 8, 7, 1)
CPACC(15, mcr, 0, 8, 5, 0)
CPACC(15, mcr, 0, 8, 5, 1)
CPACC(15, mcr, 0, 8, 6, 0)
CPACC(15, mcr, 0, 8, 6, 1)
CPACC(15, mrc, 0, 9, 0, 0)
CPACC(15, mcr, 0, 9, 0, 0)
CPACC(15, mrc, 0, 9, 0, 1)
CPACC(15, mcr, 0, 9, 0, 1)
CPACC(15, mrc, 0, 9, 1, 1)
CPACC(15, mcr, 0, 9, 1, 1)
CPACC(15, mrc, 0, 9, 1, 0)
CPACC(15, mcr, 0, 9, 1, 0)
CPACC(15, mrc, 0, 10, 0, 0)
CPACC(15, mcr, 0, 10, 0, 0)
CPACC(15, mrc, 0, 13, 0, 0)
CPACC(15, mcr, 0, 13, 0, 0)
CPACC(15, mrc, 0, 13, 0, 1)
CPACC(15, mcr, 0, 13, 0, 1)
CPACC(15, mrc, 0, 15, 0, 0)
CPACC(15, mcr, 0, 15, 0, 0)
CPACC(15, mrc, 0, 15, 1, 0)
CPACC(15, mcr, 0, 15, 1, 0)
CPACC(15, mrc, 1, 15, 1, 0)
CPACC(15, mcr, 1, 15, 1, 0)
CPACC(15, mrc, 7, 15, 0, 0)
CPACC(15, mcr, 7, 15, 0, 0)
CPACC(15, mrc, 7, 15, 1, 0)
CPACC(15, mcr, 7, 15, 1, 0)
CPACC(14, mrc, 7, 0, 0, 0)
CPACC(14, mcr, 7, 0, 0, 0)
CPACC(14, mrc, 7, 1, 0, 0)
CPACC(14, mcr, 7, 1, 0, 0)
CPACC(14, mrc, 7, 2, 0, 0)
CPACC(14, mcr, 7, 2, 0, 0)
CPACC(14, mrc, 7, 3, 0, 0)
CPACC(14, mcr, 7, 3, 0, 0)
CPACC(14, mcr, 7, 4, 0, 0)
#undef CPACC

/* A07FD0EC (slot 87): D-cache clean line by MVA, called by the clean-range loop A07FD538 once per 32-byte line --
 * ~4800 calls per LCD frame (the firmware cleans the whole 150 KB frame buffer before each DMA), ~170 k/s in Java.
 * Memory is coherent on the host, so this is a no-op; HLE_DIRECT straight to "bx lr" (the original "mcr; nop x3;
 * bx lr" preserves every register, so does this) instead of the generic stub (frame save + cp_access switch). */
__attribute__((naked, target("arm"))) static void dcache_clean_mva_nop(void) { __asm__ volatile("bx lr"); }
HLE_STUB("cp15_mcr_0_c7_c10_1", dcache_clean_mva_nop, HLE_DIRECT);

/* A07FB8A4: D-cache invalidate 4 KB by MVA (r0).  Memory is coherent on the host.  Generic stub: the original
 * (hand-written) preserves r0-r3, a direct C function would not. */
static void dcache_inv_4k(cpu_regs_t *r) { (void)r; cp15.n_dcache++; }
HLE_STUB("dcache_inv_4k", dcache_inv_4k, 0);

static int site_cp(cpu_regs_t *r, const trap_site_t *site)
{
    if (site->flags & SITEF_THUMB) return TRAP_UNHANDLED;
    if ((site->flags & SITEF_DEAD) && log_once(0x4D50340000000000ull | site->addr))
        LOGW("mmu", "CP site %08x is inside an HLE'd body but was executed (lr=%08x)", site->addr, r->r[14]);
    if (!cp_exec_insn(r, site->orig, NULL)) return TRAP_UNHANDLED;
    r->r[15] += 4;
    return TRAP_DONE;
}

/* raw MRC/MCR (code mkimage did not patch): modelled registers are emulated, anything else stops the guest */
static int insn_cp(cpu_regs_t *r, uint32_t insn, bool thumb)
{
    unsigned cp = (insn >> 8) & 15;
    if (thumb || (cp != 15 && cp != 14) || (insn >> 28) == 0xF) return TRAP_UNHANDLED;
    if (!arm_cond_passed(insn >> 28, r->cpsr)) { r->r[15] += 4; return TRAP_DONE; }
    cpu_regs_t t = *r;
    bool ok;
    if (!cp_exec_insn(&t, insn, &ok) || !ok) return TRAP_UNHANDLED;
    if (log_once(0x4D50350000000000ull | r->r[15]))
        LOGW("mmu", "raw %s p%u at pc=%08x emulated (site not patched in the image)", insn & (1u << 20) ? "MRC" : "MCR",
             cp, r->r[15]);
    *r = t;
    r->r[15] += 4;
    return TRAP_DONE;
}

/* SIGSEGV in the VM window: lazy re-walk of that page, else it is a guest data/prefetch abort */
static int vm_fault(cpu_regs_t *r, uint32_t addr, bool is_exec)
{
    uint32_t *slot = cur_slot(addr);
    uint32_t e = want(addr & ~0xFFFu);
    if (slot && e != *slot) {
        LOGD("mmu", "lazy page-in %08x (pc=%08x): PTE changed without TLB maintenance", addr, r->r[15]);
        apply(addr, slot, e);
        return TRAP_RETRY;
    }
    uint32_t pa;
    int prot;
    char k;
    bool valid = translate_page(addr, &pa, &prot, &k);
    if (is_exec) { cp15.ifsr = valid ? 0xD : 0x7; }
    else { cp15.dfsr = valid ? 0xD : 0x7; cp15.far = addr; }
    LOGE("mmu", "guest %s abort at %08x (pc=%08x): %s", is_exec ? "prefetch" : "data", addr, r->r[15],
         !(cp15.sctlr & SCTLR_M) ? "MMU off, VM window unmapped" : valid ? "permission fault" : "translation fault");
    return TRAP_UNHANDLED;
}

void mmu_reset(void)
{
    cp15.sctlr &= ~SCTLR_M;
    mmu_sync_all();                    /* M=0: every page back to default */
    memset(&cp15, 0, sizeof cp15);
    cp15.sctlr = SCTLR_RESET;
    cp15.dtcm = cp15.itcm = 0x10;      /* pmb887x-emu tcm.c reset: 8 KB, disabled */
    compared_once = false;
    unsigned vm = st.vm_pages, ov = st.overrides;
    memset(&st, 0, sizeof st);
    st.vm_pages = vm;
    st.overrides = ov;
}

static void mmu_exit_report(void)
{
    LOGI("mmu", "CP15: SCTLR=%08x TTBR=%08x DACR=%08x FCSE=%08x ITCM=%08x DTCM=%08x; TLB all %llu, by MVA %llu, "
         "I-cache all %llu / MVA %llu, D-cache %llu, other %llu",
         cp15.sctlr, cp15.ttbr, cp15.dacr, cp15.fcse, cp15.itcm, cp15.dtcm, (unsigned long long)cp15.n_tlb_all,
         (unsigned long long)cp15.n_tlb_mva, (unsigned long long)cp15.n_icache_all,
         (unsigned long long)cp15.n_icache_mva, (unsigned long long)cp15.n_dcache, (unsigned long long)cp15.n_other);
    LOGI("mmu", "I-cache by MVA: %llu inside the ext heap, %llu skipped (not readable)",
         (unsigned long long)n_icache_mva_ext, (unsigned long long)n_icache_mva_skip);
    LOGI("mmu", "shadow MMU: %u VM pages, %u overrides; syncs all %u / page %u; mmap %u, unmap %u", st.vm_pages,
         st.overrides, st.syncs_all, st.syncs_page, st.maps, st.unmaps);
    if (cp15.sctlr & SCTLR_M) mmu_compare(LOG_INFO, log_level >= LOG_DBG);
}

static int mmu_init(void)
{
    memset(&cp15, 0, sizeof cp15);
    cp15.sctlr = SCTLR_RESET;
    cp15.dtcm = cp15.itcm = 0x10;
    trap_register_site_kind(SITE_CP, site_cp);
    trap_register_insn(0x0F000010u, 0x0E000010u, false, insn_cp, "MRC/MCR p14/p15 (virtual CP15)");
    trap_register_fault(VMWIN_BASE, VMWIN_BASE + VMWIN_SIZE, vm_fault);
    at_exit_hook(mmu_exit_report);
    return 0;
}
EL71_DEVICE(mmu, .init = mmu_init, .prio = 1);
