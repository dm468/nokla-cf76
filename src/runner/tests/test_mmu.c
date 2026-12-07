/* tests/test_mmu.c — M1-T3: virtual CP15 + shadow MMU.
 *  mmu_cp15      accessor stubs through the real HLE slots (patches/hle.tsv), raw MRC/MCR, test-and-clean flags
 *  mmu_shadow    synthetic L1/L2 at 0x8C000/0x90000: VM-window pages alias the SDRAM memfd (write by phys, read by
 *                virt), TLB by MVA maps/unmaps, lazy fault page-in, SDRAM page override and restore, M=0 unmaps,
 *                guest-table-vs-process compare = 0 discrepancies
 *  mmu_image     (only if ../build/el71-native.bin exists) runs the firmware's own A05467A4 + A0546930 (MMU setup),
 *                A04AF454(…, 0) -> A04D3FC0 (VM init) and A054CEA8 (VM map) natively, then checks memfd aliasing
 *                and the compare dump. */
#define _GNU_SOURCE
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "test.h"
#include "mem.h"
#include "hle.h"
#include "trap.h"
#include "mmu.h"
#include "log.h"

#define L1 0x0008C000u
#define L2A 0x00090000u          /* coarse table for MB AC0 */
#define L2B 0x00090400u          /* coarse table for MB A8F (identity small pages, one override) */
#define CODE 0xA8F00000u         /* guest test code */
#define GSTK 0x00083000u         /* guest stack (SRAM mode-stack area, unused in tests) */
#define AP3 (0xFFu << 4)         /* small/large page AP0..AP3 = 3 */

static bool tsv_loaded;
static void load_tsv(void)
{
    if (tsv_loaded) return;
    const char *p = access("../patches/hle.tsv", R_OK) == 0 ? "../patches/hle.tsv" : "patches/hle.tsv";
    int lv = log_level;
    log_level = LOG_ERR;
    hle_load_tsv(p);
    log_level = lv;
    tsv_loaded = true;
}

static uint32_t slot_call(unsigned slot, uint32_t r0)
{
    uint32_t a[1] = { r0 };
    return hle_call_guest(HLE_SLOT_ADDR(slot), a, 1, GSTK);
}
/* slot numbers from patches/hle.tsv */
enum { S_MIDR = 64, S_CTR = 65, S_TCMTR = 66, S_SCTLR_R = 67, S_SCTLR_W = 68, S_TTBR_R = 69, S_TTBR_W = 70,
       S_DACR_W = 72, S_TESTCLEAN = 91, S_TLB_ALL = 94, S_TLB_MVA = 95, S_DTCM_W = 107, S_DCINV4K = 193 };

static void put_code(uint32_t at, const uint32_t *w, unsigned n)
{
    memcpy((void *)(uintptr_t)at, w, n * 4);
    __builtin___clear_cache((char *)(uintptr_t)at, (char *)(uintptr_t)at + n * 4);
}

TEST(mmu_cp15)
{
    load_tsv();
    mmu_reset();
    CHECK_EQ(slot_call(S_MIDR, 0), 0x41069265);
    CHECK_EQ(slot_call(S_CTR, 0), 0x01DD20D2);
    CHECK_EQ(slot_call(S_TCMTR, 0), 0x00010001);
    CHECK_EQ(slot_call(S_SCTLR_R, 0), SCTLR_RESET);
    slot_call(S_SCTLR_W, (SCTLR_RESET & ~5u) | 0x4202);      /* what A07FD5A8 writes: A=1 R=1 RR=1, M=0 */
    CHECK_EQ(cp15.sctlr, (SCTLR_RESET & ~5u) | 0x4202);
    CHECK_EQ(slot_call(S_SCTLR_R, 0), (SCTLR_RESET & ~5u) | 0x4202);
    slot_call(S_TTBR_W, 0x8C078);
    CHECK_EQ(slot_call(S_TTBR_R, 0), 0x8C078);
    CHECK_EQ(slot_call(S_TESTCLEAN, 0) & (1u << 30), 1u << 30);
    slot_call(S_DTCM_W, 0x2011);
    CHECK_EQ(cp15.dtcm, 0x2011);
    uint32_t r0 = slot_call(S_DCINV4K, 0xA8001000);           /* no-op, r0 preserved */
    CHECK_EQ(r0, 0xA8001000);
    /* raw MRC/MCR (not patched): ID, SCTLR round trip, test-and-clean into APSR_nzcv, CP14 JIDR */
    static const uint32_t code[] = {
        0xEE110F10, /* 0: mrc p15,0,r0,c1,c0,0 (SCTLR; MIDR itself is readable from user under qemu) */ 0xE12FFF1E,
        0xEE170F7A, /* 8: mrc p15,0,r0,c7,c10,3 */ 0xE12FFF1E,
        0xEE17FF7A, /* 16: mrc p15,0,APSR_nzcv,c7,c10,3 */ 0x03A00001, /* moveq r0,#1 */ 0x13A00000, /* movne r0,#0 */
        0xE12FFF1E,
        0xEE0D0F30, /* 32: mcr p15,0,r0,c13,c0,1 (CONTEXTID) */ 0xEE1D0F30, /* mrc p15,0,r0,c13,c0,1 */ 0xE12FFF1E,
        0xEEF00E10, /* 44: mrc p14,7,r0,c0,c0,0 (JIDR) */ 0xE12FFF1E,
        0x03A00000, /* 52: moveq r0,#0 (cond) */ 0x0E070F15, /* mcreq p15,0,r0,c7,c5,0 cond (Z=0 -> skipped) */
        0xE12FFF1E,
    };
    put_code(CODE, code, ARRAY_SIZE(code));
    uint32_t a[1] = { 0x1234 };
    CHECK_EQ(hle_call_guest(CODE + 0, a, 1, GSTK), cp15.sctlr);
    CHECK_EQ(hle_call_guest(CODE + 8, a, 1, GSTK) & (1u << 30), 1u << 30);
    CHECK_EQ(hle_call_guest(CODE + 16, a, 1, GSTK), 1);
    a[0] = 0xC0FFEE;
    CHECK_EQ(hle_call_guest(CODE + 32, a, 1, GSTK), 0xC0FFEE);
    CHECK_EQ(hle_call_guest(CODE + 44, a, 1, GSTK), 0);
    uint64_t ic = cp15.n_icache_all;
    a[0] = 7;
    CHECK_EQ(hle_call_guest(CODE + 52, a, 1, GSTK), 7);       /* hle_call_guest starts with cpsr flags 0: Z=0 */
    CHECK_EQ(cp15.n_icache_all, ic);
    mmu_reset();
}

static uint32_t *l1(void) { return (uint32_t *)(uintptr_t)L1; }
static uint32_t *l2a(void) { return (uint32_t *)(uintptr_t)L2A; }
static uint32_t *l2b(void) { return (uint32_t *)(uintptr_t)L2B; }
static uint32_t rd(uint32_t a) { return *(volatile uint32_t *)(uintptr_t)a; }
static void wr(uint32_t a, uint32_t v) { *(volatile uint32_t *)(uintptr_t)a = v; }

TEST(mmu_shadow)
{
    load_tsv();
    mmu_reset();
    memset(l1(), 0, 0x4000);
    memset(l2a(), 0, 0x800);
    /* identity sections: SRAM MB 0 (incl. DTCM, SRAM), SDRAM A80..A8E, I/O F0 + mirror F8 -> F0 */
    l1()[0x000] = 0x00000000u | (3u << 10) | 2;
    for (uint32_t mb = 0xA80; mb < 0xA8F; mb++) l1()[mb] = (mb << 20) | (3u << 10) | 2;
    l1()[0xF00] = 0xF0000000u | (3u << 10) | 2;
    l1()[0xF80] = 0xF0000000u | (3u << 10) | 2;
    /* MB A8F: coarse, identity small pages, page A8F10000 -> phys A8020000 (A06249D4-style override) */
    for (unsigned i = 0; i < 256; i++) l2b()[i] = (0xA8F00000u + i * 0x1000) | AP3 | 2;
    l1()[0xA8F] = L2B | 1;
    /* VM window MB AC0: coarse; AC000000 -> A8010000, AC001000 -> A8020000 */
    l1()[0xAC0] = L2A | 1;
    l2a()[0] = 0xA8010000u | AP3 | 2;
    l2a()[1] = 0xA8020000u | AP3 | 2;

    CHECK_EQ(mmu_host_prot(0xAC000000), PROT_NONE);
    slot_call(S_TTBR_W, L1);
    slot_call(S_DACR_W, 1);
    slot_call(S_TLB_ALL, 0);
    CHECK(!mem_readable(0xAC000000, 4));                       /* M=0: VM window still unmapped */
    slot_call(S_SCTLR_W, slot_call(S_SCTLR_R, 0) | SCTLR_M);  /* MMU on -> full sync */
    mmu_stats_t s;
    mmu_get_stats(&s);
    CHECK_EQ(s.vm_pages, 2);
    CHECK(mem_readable(0xAC000000, 8) && mem_writable(0xAC001FF0, 16));
    CHECK(!mem_readable(0xAC002000, 4));
    /* write by phys -> visible by virt, and back */
    wr(0xA8010010, 0x11223344);
    CHECK_EQ(rd(0xAC000010), 0x11223344);
    wr(0xAC001020, 0x55667788);
    CHECK_EQ(rd(0xA8020020), 0x55667788);
    /* override page in the SDRAM identity range */
    CHECK_EQ(s.overrides, 0);
    l2b()[0x10] = 0xA8020000u | AP3 | 2;
    slot_call(S_TLB_MVA, 0xA8F10000);
    CHECK_EQ(rd(0xA8F10020), 0x55667788);
    mmu_get_stats(&s);
    CHECK_EQ(s.overrides, 1);
    CHECK_EQ(mmu_compare(LOG_INFO, true), 0);
    /* map a new VM page via TLB by MVA, unmap another */
    l2a()[2] = 0xA8030000u | AP3 | 2;
    wr(0xA8030000, 0xCAFEBABE);
    slot_call(S_TLB_MVA, 0xAC002000);
    CHECK_EQ(rd(0xAC002000), 0xCAFEBABE);
    l2a()[0] = 0;
    slot_call(S_TLB_MVA, 0xAC000000);
    CHECK(!mem_readable(0xAC000000, 4));
    CHECK_EQ(mmu_host_prot(0xAC000000), PROT_NONE);
    /* lazy page-in: PTE written without TLB maintenance, guest load faults -> re-walk -> retry */
    l2a()[3] = 0xA8040000u | AP3 | 2;
    wr(0xA8040008, 0x0BADF00D);
    static const uint32_t ldr_code[] = { 0xE5900000, /* ldr r0,[r0] */ 0xE12FFF1E };
    put_code(CODE + 0x100, ldr_code, 2);
    uint32_t a[1] = { 0xAC003008 };
    CHECK_EQ(hle_call_guest(CODE + 0x100, a, 1, GSTK), 0x0BADF00D);
    /* large page (64 KB) in a coarse table: AC010000..AC01FFFF -> A8100000.. */
    for (unsigned i = 0x10; i < 0x20; i++) l2a()[i] = 0xA8100000u | AP3 | 1;
    slot_call(S_TLB_ALL, 0);
    wr(0xA810F00C, 0x7777AAAA);
    CHECK_EQ(rd(0xAC01F00C), 0x7777AAAA);
    /* DACR: domain 0 no access -> pages go away; client again -> back */
    slot_call(S_DACR_W, 0);
    CHECK(!mem_readable(0xAC002000, 4));
    slot_call(S_DACR_W, 1);
    CHECK(mem_readable(0xAC002000, 4));
    /* restore the SDRAM page to identity */
    l2b()[0x10] = 0xA8F10000u | AP3 | 2;
    wr(0xA8F10020, 0);   /* still the override: writes A8020020 */
    CHECK_EQ(rd(0xA8020020), 0);
    wr(0xA8020020, 0x55667788);
    slot_call(S_TLB_MVA, 0xA8F10000);
    wr(0xA8F10020, 0x99);
    CHECK_EQ(rd(0xA8020020), 0x55667788);
    mmu_get_stats(&s);
    CHECK_EQ(s.overrides, 0);
    CHECK_EQ(mmu_compare(LOG_INFO, true), 0);
    /* a guest mapping the host cannot serve is reported */
    l1()[0x500] = 0xF7000000u | (3u << 10) | 2;     /* 50000000 -> F7000000 */
    CHECK_EQ(mmu_compare(LOG_WARN, false), 1);
    l1()[0x500] = 0;
    /* MMU off: VM window unmapped again */
    slot_call(S_SCTLR_W, slot_call(S_SCTLR_R, 0) & ~SCTLR_M);
    CHECK(!mem_readable(0xAC002000, 4));
    mmu_get_stats(&s);
    CHECK_EQ(s.vm_pages, 0);
    mmu_reset();
    memset(l1(), 0, 0x4000);
}

/* ---- firmware's own MMU code on the real image ---- */
static const char *image_path(void)
{
    static const char *c[] = { "../build/el71-native.bin", "build/el71-native.bin" };
    for (unsigned i = 0; i < ARRAY_SIZE(c); i++) if (access(c[i], R_OK) == 0) return c[i];
    return NULL;
}

static uint32_t gcall(uint32_t fn, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    uint32_t a[4] = { a0, a1, a2, a3 };
    return hle_call_guest(fn, a, 4, 0x00082A4C);    /* SYS stack top, as after the reset code */
}

/* TCT_Protect/Unprotect belong to the Nucleus HLE (M1-T4); bind no-op stand-ins only while that stub is absent */
static void stand_in_nop(cpu_regs_t *r) { (void)r; }
static void stand_in(unsigned slot, const char *name)
{
    if (!hle_find_stub(name)) {
        printf("  (stand-in for %s: no stub in this runner yet)\n", name);
        hle_bind_fn(slot, (void *)stand_in_nop, 0, name);
    }
}

TEST(mmu_image)
{
    const char *img = image_path();
    if (!img) { printf("  (skip: no build/el71-native.bin)\n"); return; }
    load_tsv();
    mmu_reset();
    if (!mem_flash_len) {
        int fd = open(img, O_RDONLY | O_CLOEXEC);
        struct stat stt;
        fstat(fd, &stt);
        uint32_t len = (stt.st_size > FLASH_SIZE ? FLASH_SIZE : (uint32_t)stt.st_size) & ~0xFFFu;
        CHECK(mmap((void *)FLASH_BASE, len, PROT_READ | PROT_EXEC, MAP_SHARED | MAP_FIXED, fd, 0) == (void *)FLASH_BASE);
        CHECK(mmap((void *)FLASH_ALIAS, len, PROT_READ, MAP_SHARED | MAP_FIXED, fd, 0) == (void *)FLASH_ALIAS);
        mem_note(FLASH_BASE, len, PROT_READ | PROT_EXEC, "flash");
        mem_note(FLASH_ALIAS, len, PROT_READ, "flash-b0");
        mem_flash_fd = fd;
        mem_flash_len = len;
        const char *sites = access("../build/patches.bin", R_OK) == 0 ? "../build/patches.bin" : "build/patches.bin";
        int lv = log_level;
        log_level = LOG_ERR;
        trap_load_sites(sites);
        log_level = lv;
    }
    /* RW data + zero ZI as the C init does (A12E122C -> A8F57A70, ZI A8D80000..A8F57A70) */
    memset((void *)0xA8D80000, 0, 0xA8F57A70 - 0xA8D80000);
    memcpy((void *)0xA8F57A70, (void *)0xA12E122C, 0xA8F68530 - 0xA8F57A70);
    test_arm_fatal();
    gcall(0xA07FD5A8, 0, 0, 0, 0);                  /* SCTLR setup (A=1, R=1, V=0, M=0) */
    CHECK_EQ(test_fatal_count, 0);
    gcall(0xA05467A4, 0, 0, 0, 0);                  /* build L1/L2 from the static tables, TTBR, DACR */
    CHECK_EQ(test_fatal_count, 0);
    CHECK_EQ(cp15.ttbr & 0xFFFFC000u, 0x8C000);
    CHECK_EQ(cp15.dacr, 1);
    CHECK_EQ(cp15.sctlr & SCTLR_M, 0);
    gcall(0xA0546930, 0, 0, 0, 0);                  /* SCTLR.M = 1 -> full shadow sync */
    CHECK_EQ(test_fatal_count, 0);
    CHECK_EQ(cp15.sctlr & SCTLR_M, 1);
    printf("  SCTLR=%08x TTBR=%08x DACR=%08x  *A8E2A554=%08x\n", cp15.sctlr, cp15.ttbr, cp15.dacr, rd(0xA8E2A554));
    CHECK_EQ(mmu_compare(LOG_INFO, true), 0);
    stand_in(7, "TCT_Protect");
    stand_in(8, "TCT_Unprotect");
    stand_in(9, "TCT_Unprotect_Specific");
    /* VM manager init: A04AF454(_, 0) -> A04D3FC0(ctx, AC000000, 0x1800000, A8000000, 0xD80000) */
    uint32_t rc = gcall(0xA04AF454, 0, 0, 0, 0);
    printf("  A04AF454(.,0) -> %08x, fatal=%d %s\n", rc, test_fatal_count, test_fatal_what);
    CHECK_EQ(test_fatal_count, 0);
    mmu_stats_t s0, s1;
    mmu_get_stats(&s0);
    /* first VM mapping like the heap does: A054CEA8(virt, phys, n) */
    uint32_t va = 0xAC000000u, pa = 0xA8010000u;
    CHECK_EQ(rc, 1);                                /* A04AF454 returns 1 on success (no SExit taken) */
    CHECK_EQ(rd(0xA8E2A554), 0x8C000);              /* VM init stored the L1 base that A054CEA8 walks */
    CHECK(s0.vm_pages > 0);                         /* VM init unmapped the 1:1 placeholders, mapped its pool */
    gcall(0xA054CEA8, va, pa, 2, 0);
    CHECK_EQ(test_fatal_count, 0);
    mmu_get_stats(&s1);
    printf("  after A054CEA8(%08x,%08x,2): VM pages %u -> %u, TLB-by-MVA %llu\n", va, pa, s0.vm_pages, s1.vm_pages,
           (unsigned long long)cp15.n_tlb_mva);
    CHECK_EQ(s1.vm_pages, s0.vm_pages + 2);
    wr(pa + 0x44, 0xFEEDFACE);
    CHECK_EQ(rd(va + 0x44), 0xFEEDFACE);
    wr(va + 0x1048, 0x13572468);
    CHECK_EQ(rd(pa + 0x1048), 0x13572468);
    CHECK_EQ(mmu_compare(LOG_INFO, false), 0);
    /* unmap through the firmware: A054CDD8(virt, n) */
    gcall(0xA054CDD8, va, 2, 0, 0);
    CHECK_EQ(test_fatal_count, 0);
    CHECK(!mem_readable(va, 4));
    CHECK_EQ(mmu_compare(LOG_INFO, false), 0);
    mmu_reset();
}
