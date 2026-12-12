/* dev/exthp.c — extra ELF heap above the original SDRAM (exthp.h).  Off unless EL71_EXTHEAP_MB is set.
 * EL71_EXTHEAP_MODE=big (default): two arenas in reserved address space (PROT_NONE), made RWX in 4 MB steps when
 * no free block fits ("grow on demand"); the limit is MemAvailable - EL71_EXTHEAP_RESERVE_MB - allocated-but-
 * untouched bytes (mincore of the arenas), cached 100 ms.  EL71_EXTHEAP_MODE=windows: the old fixed windows.
 *
 * Allocator: boundary tags in guest memory, 16-byte header before every payload (payload 16-aligned):
 *   p-16  u32 size|USED   whole block size incl. header, multiple of 16
 *   p-12  u32 EXTHP_MAGIC never equal to the firmware heap descriptor, so a firmware mfree() of an ext pointer
 *                         takes its "MemSysFreeInvalMemPtr" path (svc 2 at A0092DA0), which we catch
 *   p-8   u32 user size   (the firmware realloc reads the old size here)
 *   p-4   u32 prev size   size of the block just below (for backward coalescing)
 * Free blocks keep next/prev free-list links in their first payload words; 27 power-of-two bins, first fit.
 * The region is MAP_NORESERVE anonymous memory: untouched pages cost nothing, freed blocks >= 64 KB get
 * MADV_DONTNEED on their whole pages, so RSS follows the live set.  Everything runs on thread F. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include "dev.h"
#include "exthp.h"
#include "flash.h"
#include "hle.h"
#include "log.h"
#include "mem.h"
#include "mmu.h"
#include "timers.h"

#define EXTHP_MAGIC 0x50485845u          /* "EXHP" */
#define USED 1u
#define HDR 16u
#define MINBLK 32u
#define NBINS 27
#define SLOT_MALLOC 410                  /* free slots (hle.tsv uses <= 277, hostnet 400..402, runner 496..511) */
#define SLOT_MFREE  411
#define SLOT_CALLOC 412
#define SLOT_REALLOC 413
#define SLOT_FREERAM 414
#define SWILIB_PTR 0xA8F6A490u                   /* ElfPack: RAM library table (0 = flash A0074000) */
#define TRIM_MIN 0x10000u

uint32_t exthp_size;
uint32_t exthp_lo[EXTHP_NAR] = { 0xA9100000u, 0xAD800000u }, exthp_sz[EXTHP_NAR];
static uint32_t win_max[EXTHP_NAR] = { 0xAC000000u - 0xA9100000u, 0xB0000000u - 0xAD800000u };
/* big mode: 80100000-8FFFFFFF + 90100000-9FFFFFFF.  Below A0000000 nothing of the firmware map lives; the first MB of
 * each 256 MB is skipped because GetLangMesIntoWS (A08DF358 -> A08DE668) decodes bits 16..27 of a value as the LGP
 * group (0..5 exist) before ElfPack's "string pointer" fallback: 8000xxxx..8005xxxx would read as a language text. */
static const uint32_t big_lo[EXTHP_NAR] = { 0x80100000u, 0x90100000u };
static const uint32_t big_max[EXTHP_NAR] = { 0x90000000u - 0x80100000u, 0xA0000000u - 0x90100000u };
#define GROW_STEP 0x400000u
static bool big;                          /* EL71_EXTHEAP_MODE != windows */
static int64_t reserve_bytes = 48ll << 20;            /* EL71_EXTHEAP_RESERVE_MB (64-bit: PC tests with GBs) */
static uint32_t cap_bytes;                            /* EL71_EXTHEAP_MAX_MB, 0 = none */
static bool mode_big(void)
{
    const char *m = getenv("EL71_EXTHEAP_MODE");
    return !(m && !strcmp(m, "windows"));
}
static uint32_t bins[NBINS];             /* head block address of each free list, 0 = empty */
static uint32_t arena_end(uint32_t p)     /* sentinel block of the arena holding p (USED, size HDR) */
{
    return p - exthp_lo[0] < exthp_sz[0] ? exthp_lo[0] + exthp_sz[0] - HDR : exthp_lo[1] + exthp_sz[1] - HDR;
}
static uint64_t n_alloc, n_free, n_fwfree, n_fail, n_trim, n_grow, n_budget_fail, n_refresh;
static uint32_t used_bytes, peak_bytes, free_bytes;

#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))
static inline uint32_t bsize(uint32_t b) { return W(b) & ~15u; }
static inline uint32_t bnext(uint32_t b) { return b + bsize(b); }
static inline uint32_t bprev(uint32_t b) { return b - W(b + 12); }

static int bin_of(uint32_t sz)
{
    int i = 31 - __builtin_clz(sz) - 5;          /* 32..63 -> 0 */
    return i < 0 ? 0 : i >= NBINS ? NBINS - 1 : i;
}

static void list_add(uint32_t b)
{
    int i = bin_of(bsize(b));
    W(b + HDR) = bins[i];
    W(b + HDR + 4) = 0;
    if (bins[i]) W(bins[i] + HDR + 4) = b;
    bins[i] = b;
}

static void list_del(uint32_t b)
{
    uint32_t nx = W(b + HDR), pv = W(b + HDR + 4);
    if (pv) W(pv + HDR) = nx;
    else bins[bin_of(bsize(b))] = nx;
    if (nx) W(nx + HDR + 4) = pv;
}

static void set_free(uint32_t b, uint32_t sz)
{
    W(b) = sz;
    W(b + 4) = EXTHP_MAGIC;
    W(b + 8) = 0;
    W(bnext(b) + 12) = sz;
}

static void trim_block(uint32_t b)
{
    uint32_t sz = bsize(b);
    if (sz < TRIM_MIN) return;
    uint32_t lo = (b + HDR + 8 + 0xFFF) & ~0xFFFu, hi = (b + sz) & ~0xFFFu;
    if (hi > lo && !madvise((void *)(uintptr_t)lo, hi - lo, MADV_DONTNEED)) n_trim++;
}

static void map_l1(bool grown);

/* ---- big mode: memory budget ----
 * headroom = MemAvailable - reserve - (bytes ELFs hold but have not touched yet).  Untouched = used - resident pages
 * of the arenas (mincore; free blocks < 64 KB stay resident, so this errs on the safe side by at most that).  The
 * value is refreshed at most every 100 ms; in between, allocations count as untouched and frees as given back. */
static int64_t bud_avail;                 /* headroom at the last refresh */
static uint32_t bud_used;                 /* used_bytes at the last refresh */
static uint64_t bud_t;
static uint32_t last_memavail_kb, last_resident_kb, min_headroom_kb = ~0u;
static unsigned char mvec[0x10000];       /* mincore vector, 256 MB per call */

static uint32_t memavail_kb(void)
{
    char buf[256];
    FILE *f = fopen("/proc/meminfo", "r");
    unsigned long v = 0;
    if (!f) return 0;
    while (fgets(buf, sizeof buf, f))
        if (sscanf(buf, "MemAvailable: %lu", &v) == 1) break;
    fclose(f);
    return (uint32_t)v;
}

static uint64_t arena_resident(void)
{
    uint64_t r = 0;
    for (int i = 0; i < EXTHP_NAR; i++)
        for (uint32_t off = 0; off < exthp_sz[i]; off += sizeof mvec * 0x1000u) {
            uint32_t len = exthp_sz[i] - off < sizeof mvec * 0x1000u ? exthp_sz[i] - off : sizeof mvec * 0x1000u;
            if (mincore((void *)(uintptr_t)(exthp_lo[i] + off), len, mvec)) continue;
            for (uint32_t k = 0; k < len / 0x1000u; k++) r += mvec[k] & 1;
        }
    return r * 0x1000u;
}

static int64_t headroom(bool fresh)
{
    uint64_t now = host_now_ns();
    if (fresh || !bud_t || now - bud_t > 100000000ull) {
        uint32_t ma = memavail_kb();
        uint64_t res = arena_resident();
        int64_t untouched = (int64_t)used_bytes - (int64_t)res;
        if (untouched < 0) untouched = 0;
        bud_avail = ma ? (int64_t)ma * 1024 - reserve_bytes - untouched : 0;
        bud_used = used_bytes;
        bud_t = now;
        n_refresh++;
        last_memavail_kb = ma;
        last_resident_kb = (uint32_t)(res >> 10);
    }
    int64_t h = bud_avail - ((int64_t)used_bytes - (int64_t)bud_used);
    if (cap_bytes && (int64_t)cap_bytes - (int64_t)used_bytes < h) h = (int64_t)cap_bytes - (int64_t)used_bytes;
    if (h < 0) h = 0;
    return h;
}

/* GetFreeRamAvail: what one ELF can still get, bounded by the address space left */
static uint32_t ext_avail(void)
{
    if (!exthp_size) return 0;
    if (!big) return free_bytes;
    uint64_t va = free_bytes;
    for (int i = 0; i < EXTHP_NAR; i++) va += exthp_lo[i] ? win_max[i] - exthp_sz[i] : 0;
    int64_t h = headroom(false);
    uint64_t v = (uint64_t)h < va ? (uint64_t)h : va;
    if (v >> 10 < min_headroom_kb) min_headroom_kb = (uint32_t)(v >> 10);
    return v > 0xFFFFFFF0u ? 0xFFFFFFF0u : (uint32_t)v;
}

/* put a fresh free block (or the whole first chunk) at the end of arena i */
static void arena_add(int i, uint32_t delta)
{
    uint32_t lo = exthp_lo[i], sz = exthp_sz[i];
    if (!sz) {                                   /* first chunk: free block + sentinel */
        uint32_t end = lo + delta - HDR;
        W(end) = HDR | USED;
        W(end + 4) = EXTHP_MAGIC;
        set_free(lo, delta - HDR);
        W(lo + 12) = 0;                          /* no block below */
        list_add(lo);
        free_bytes += delta - HDR;
    } else {                                     /* the old sentinel becomes the head of the new free block */
        uint32_t b = lo + sz - HDR, end = lo + sz + delta - HDR, bsz = delta;
        W(end) = HDR | USED;
        W(end + 4) = EXTHP_MAGIC;
        if (W(b + 12)) {
            uint32_t pv = bprev(b);
            if (!(W(pv) & USED)) { list_del(pv); bsz += bsize(pv); b = pv; }
        }
        W(b) = bsz;                              /* set_free needs the size before bnext() */
        set_free(b, bsz);
        list_add(b);
        free_bytes += delta;
    }
    exthp_sz[i] = sz + delta;
    exthp_size += delta;
}

/* big mode: make room for a block of `need` bytes (header included) by growing an arena; false = no address space */
static bool ext_grow(uint32_t need)
{
    for (int i = 0; i < EXTHP_NAR; i++) {
        if (!exthp_lo[i]) continue;
        uint32_t sz = exthp_sz[i], room = win_max[i] - sz;
        uint32_t want = (need + 2 * HDR + GROW_STEP - 1) & ~(GROW_STEP - 1);
        if (want > room) {
            if (need + 2 * HDR > room) continue;
            want = room;
        }
        if (mprotect((void *)(uintptr_t)(exthp_lo[i] + sz), want, PROT_READ | PROT_WRITE | PROT_EXEC)) {
            if (log_once(0x4558470000000000ull | i)) LOGW("exthp", "mprotect arena %d +%u kB: %s", i, want >> 10, strerror(errno));
            continue;
        }
        mem_note(exthp_lo[i], sz + want, PROT_READ | PROT_WRITE | PROT_EXEC, i ? "exthp1" : "exthp0");
        arena_add(i, want);
        n_grow++;
        map_l1(true);
        return true;
    }
    return false;
}

static uint32_t ext_malloc(uint32_t n)
{
    if (n > (big ? 0x1FE00000u : exthp_size)) { n_fail++; return 0; }
    if (big && (int64_t)n + HDR > headroom(n >= 0x40000u)) {
        n_fail++;
        n_budget_fail++;
        if (log_once(0x4558420000000000ull | (n >> 16)))
            LOGI("exthp", "malloc(%u): over the memory budget (headroom %lld kB, MemAvailable %u kB, reserve %u kB, used %u kB)",
                 n, (long long)(headroom(false) >> 10), last_memavail_kb, (unsigned)(reserve_bytes >> 10), used_bytes >> 10);
        return 0;
    }
    for (int pass = 0; pass < 2; pass++) {
    uint32_t need = (n + HDR + 15) & ~15u;
    if (need < MINBLK) need = MINBLK;
    for (int i = bin_of(need); i < NBINS; i++) {
        for (uint32_t b = bins[i]; b; b = W(b + HDR)) {
            uint32_t sz = bsize(b);
            if (sz < need) continue;
            list_del(b);
            if (sz - need >= MINBLK) {                   /* split, the tail stays free */
                W(b) = need;
                set_free(b + need, sz - need);
                list_add(b + need);
                sz = need;
            }
            W(b) = sz | USED;
            W(b + 4) = EXTHP_MAGIC;
            W(b + 8) = n;
            W(bnext(b) + 12) = sz;
            n_alloc++;
            used_bytes += sz;
            free_bytes -= sz;
            if (used_bytes > peak_bytes) peak_bytes = used_bytes;
            return b + HDR;
        }
    }
    if (!big || pass || !ext_grow((n + HDR + 15) & ~15u)) break;
    }
    n_fail++;
    if (log_once(0x4558480000000000ull | (n >> 12)))
        LOGW("exthp", "out of memory: malloc(%u) with %u bytes free (fragmented or full)", n, free_bytes);
    return 0;
}

static bool valid_block(uint32_t p)
{
    if (!exthp_owns(p) || (p & 15)) return false;
    uint32_t b = p - HDR;
    return W(b + 4) == EXTHP_MAGIC && (W(b) & USED) && bsize(b) >= MINBLK && bnext(b) <= arena_end(p);
}

static void ext_free(uint32_t p, uint32_t lr)
{
    if (!valid_block(p)) {
        if (log_once(0x4558460000000000ull | p)) LOGW("exthp", "mfree(%08x) from %08x: not a live ext block, ignored", p, lr);
        return;
    }
    uint32_t b = p - HDR, sz = bsize(b), own = sz;
    n_free++;
    used_bytes -= sz;
    free_bytes += sz;
    uint32_t nx = b + sz;
    if (!(W(nx) & USED)) { list_del(nx); sz += bsize(nx); }
    if (W(b + 12)) {                             /* prev size 0 = first block of its arena */
        uint32_t pv = bprev(b);
        if (!(W(pv) & USED)) { list_del(pv); sz += bsize(pv); b = pv; }
    }
    set_free(b, sz);
    if (own >= TRIM_MIN) trim_block(b);          /* small frees: neighbours were trimmed when they were freed */
    list_add(b);
}

static uint32_t ext_realloc(uint32_t p, uint32_t n, uint32_t lr)
{
    if (!p) return ext_malloc(n);
    if (!exthp_owns(p)) return 0;                /* callers send firmware blocks to the firmware realloc */
    if (!valid_block(p)) return 0;
    uint32_t old = W(p - HDR + 8);
    if (n <= bsize(p - HDR) - HDR) { W(p - HDR + 8) = n; return p; }
    uint32_t q = ext_malloc(n);
    if (!q) return 0;
    memcpy((void *)(uintptr_t)q, (void *)(uintptr_t)p, old < n ? old : n);
    ext_free(p, lr);
    return q;
}

/* ---- the ELF library entries.  Two call paths reach them:
 *  - `svc N` (old ELFs, ElfPack's own code): swi.c -> exthp_swi() below;
 *  - modern SDK ELFs call the table directly (__sys_switab_addres = the flash library A0074000 until ElfPack has
 *    built its RAM copy *(A8F6A490) ~25 s after start, e.g. the browser): the image rows (hle.tsv LIT A0074050...)
 *    point the flash entries at these slots, poke() also writes them into the RAM table.  malloc_adr()/mfree_adr() then also hand out
 *    the slots (firmware GUIs call them for ELF objects). ---- */
static const struct { uint16_t swi, slot; } lib_ent[] = {
    { 0x14, SLOT_MALLOC }, { 0x15, SLOT_MFREE }, { 0x92, SLOT_CALLOC }, { 0xBA, SLOT_REALLOC }, { 0x5F, SLOT_FREERAM },
};
static uint32_t lib_tbl, lib_pokes;

static uint32_t ext_calloc(uint32_t a, uint32_t b)
{
    uint64_t t = (uint64_t)a * b;
    uint32_t v = t > exthp_size ? 0 : ext_malloc((uint32_t)t);
    if (v) memset((void *)(uintptr_t)v, 0, (size_t)t);
    return v;
}
/* the original library entries (tail-called when the ext heap is off, so the image rows are neutral) */
#define FW_MALLOC  0xA0092F51u
#define FW_MFREE   0xA0092F93u
#define FW_CALLOC  0xA0BA6EB0u
#define FW_REALLOC 0xA0092F5Du
#define FW_FREERAM 0xA0092F9Bu
/* Only code running from RAM (ELFs) gets the ext heap: firmware patches in flash (ElfPack's loader, the user's
 * menu/idle patches) keep the firmware heap — with their blocks in ext the main menu no longer opened (PC, menu.scn). */
static inline bool from_flash(uint32_t lr) { return lr - FLASH_BASE < FLASH_SIZE; }
static void tail(cpu_regs_t *r, uint32_t fn)
{
    r->r[15] = fn & ~1u;
    if (fn & 1) r->cpsr |= CPSR_T;
    else r->cpsr &= ~CPSR_T;
}
static void hle_ext_malloc(cpu_regs_t *r)
{
    if (!exthp_size || from_flash(r->r[14])) tail(r, FW_MALLOC);
    else r->r[0] = ext_malloc(r->r[0]);
}
static void hle_ext_calloc(cpu_regs_t *r)
{
    if (!exthp_size || from_flash(r->r[14])) tail(r, FW_CALLOC);
    else r->r[0] = ext_calloc(r->r[0], r->r[1]);
}
static void hle_ext_realloc(cpu_regs_t *r)
{
    if (!exthp_size || (r->r[0] && !exthp_owns(r->r[0])) || (!r->r[0] && from_flash(r->r[14])))
        tail(r, FW_REALLOC);                     /* firmware block / flash caller: firmware realloc */
    else r->r[0] = ext_realloc(r->r[0], r->r[1], r->r[14]);
}
static void hle_ext_freeram(cpu_regs_t *r)
{
    if (!exthp_size || from_flash(r->r[14])) tail(r, FW_FREERAM);
    else r->r[0] = ext_avail();
}
static void hle_ext_mfree(cpu_regs_t *r)
{
    uint32_t p = r->r[0];
    if (p && exthp_owns(p)) ext_free(p, r->r[14]);
    else if (p) tail(r, FW_MFREE);               /* a firmware-heap block (or the ext heap is off) */
}
uint32_t exthp_free(void) { return ext_avail(); }

HLE_STUB("exthp_malloc", hle_ext_malloc, 0);
HLE_STUB("exthp_mfree", hle_ext_mfree, 0);
HLE_STUB("exthp_calloc", hle_ext_calloc, 0);
HLE_STUB("exthp_realloc", hle_ext_realloc, 0);
HLE_STUB("exthp_freeram", hle_ext_freeram, 0);

bool exthp_swi(cpu_regs_t *r, uint32_t num, uint32_t ret, bool thumb)
{
    if (!exthp_size) return false;
    uint32_t v;
    if (from_flash(ret) && num != 0x15 && num != 0xBA) return false;  /* flash patches: firmware heap (frees by owner) */
    switch (num) {
    case 0x14: v = ext_malloc(r->r[0]); break;
    case 0x15:
        if (r->r[0] && !exthp_owns(r->r[0])) return false;     /* firmware block -> firmware mfree */
        if (r->r[0]) ext_free(r->r[0], ret);
        v = r->r[0];
        break;
    case 0x92: v = ext_calloc(r->r[0], r->r[1]); break;
    case 0xBA:
        if (r->r[0] ? !exthp_owns(r->r[0]) : from_flash(ret)) return false;   /* -> firmware realloc */
        v = ext_realloc(r->r[0], r->r[1], ret);
        break;
    case 0x5F: v = ext_avail(); break;
    case 0x8014: v = hle_slot_addr(SLOT_MALLOC); break;
    case 0x8015: v = hle_slot_addr(SLOT_MFREE); break;
    default: return false;
    }
    r->r[0] = v;
    r->r[15] = ret;
    if (thumb) r->cpsr |= CPSR_T;
    else r->cpsr &= ~CPSR_T;
    return true;
}

/* svc 2 at A0092DA0 (inside the firmware free A0092D84: push {r3-r7,lr}; r4 = ptr-12; *(r4) != heap) */
bool exthp_fw_free_sexit(cpu_regs_t *r, uint32_t site)
{
    if (!exthp_size || site != 0xA0092DA0u) return false;
    uint32_t p = r->r[4] + 12;
    if (!exthp_owns(p)) return false;
    ext_free(p, 0);
    n_fwfree++;
    uint32_t sp = r->r[13];                      /* emulate pop {r3-r7,pc} */
    for (int i = 0; i < 5; i++) r->r[3 + i] = W(sp + 4 * i);
    uint32_t pc = W(sp + 20);
    r->r[13] = sp + 24;
    r->r[15] = pc & ~1u;
    if (pc & 1) r->cpsr |= CPSR_T;
    else r->cpsr &= ~CPSR_T;
    return true;
}

/* ---- Java heap (EL71_JAVAHEAP_MB, needs the ext heap and the hle.tsv row A0B38068 -> exthp_java_alloc) ----
 * The CLDC HI VM reserves its heap once at boot (~1-3 s, permanently): A00B94C0 allocates *(A8F62480) = 0x388080
 * bytes plus a side table (heap/32 + ..., 576 kB); A00BB23C clamps HeapCapacity (A8F62414) to the maximum
 * (A8F6240C), both 0x380000 = 3.5 MB from the RW-data image; A0B44A64 -> A0B38068 -> MemSys alloc type 0
 * (A0092AC8; OOM there = SExit, the VM heap is limited to 5 MB per block by A04D3A94).  The stub serves this one
 * allocation from the ext heap; without the ext heap it falls through to the firmware allocator unchanged. */
#define JH_CAP 0xA8F62414u
#define JH_MAX 0xA8F6240Cu
#define JH_RES 0xA8F62480u                /* size of the boot-time heap reservation = max + 0x8080 (0x388080) */
#define JH_ALLOC 0xA0B38068u
static uint32_t java_bytes;
static htimer_t *poke_timer;

/* ---- buffers in the ext heap handed to drivers (card/DMA) ----
 * The card driver (A04DD3F0, task T_FS: every sys_read/sys_write on 4:\ that reaches the card) turns the buffer
 * address into physical runs for the DMA by walking the firmware's own L1/L2 tables (A054643C, L1 at 0x8C000).
 * The ext windows are host memory the firmware never mapped, so the L1 entry is 0 -> SExit 8 at A0546520 (seen as
 * the browser crash with a 2.8 KB write).  Fix: describe the windows in the guest L1 as 1:1 sections (virt = phys =
 * host address): the walk then returns the address itself, the DMAC model (dmac.c) moves data at that address
 * (exthp is a mem.c region), and an unaligned buffer still takes the firmware's own bounce path.  The entries are
 * (re)checked with the boot-window poll below; the firmware does not rebuild its L1 after boot. */
static void map_l1(bool grown)    /* grown: new MBs after ext_grow (expected, not "cleared") */
{
    static bool logged;
    unsigned n = 0, busy = 0, b;
    for (int i = 0; i < EXTHP_NAR; i++) {
        if (!exthp_sz[i]) continue;
        n += mmu_guest_identity_sections(exthp_lo[i], exthp_sz[i], &b);
        busy += b;
    }
    if (n && !logged) LOGI("exthp", "guest L1: %u 1-MB sections 1:1 for the ext windows (card DMA of ext buffers)", n);
    else if (n && !grown) LOGW("exthp", "guest L1: %u ext-window entries were cleared, restored", n);
    if (n) logged = true;
    if (busy && log_once(0x45584C0000000000ull | busy))
        LOGW("exthp", "guest L1: %u MB of the ext windows already mapped by the firmware (left alone)", busy);
}

static void hle_java_alloc(cpu_regs_t *r)
{
    uint32_t n = r->r[0];
    /* EL71_EXTHP_JAVA=0: the Java heap stays in the firmware heap (A/B test; EL71_JAVAHEAP_MB is then ignored) */
    static int ext_java = -1;
    if (ext_java < 0) {
        const char *e = getenv("EL71_EXTHP_JAVA");
        ext_java = !(e && !strcmp(e, "0"));
        if (!ext_java && exthp_size) LOGI("exthp", "EL71_EXTHP_JAVA=0: Java heap block %u kB from the firmware heap", n >> 10);
    }
    if (exthp_size && ext_java) {
        uint32_t p = ext_malloc(n);
        if (p) {
            LOGI("exthp", "Java heap block %u kB from the ext heap at %08x (HeapCapacity %u kB)", n >> 10, p,
                 W(JH_CAP) >> 10);
            r->r[0] = p;
            return;
        }
    }
    r->r[1] = n;                                 /* original: MemSys alloc(type 0, size) */
    r->r[0] = 0;
    r->r[15] = 0xA0092AC8u;
    r->cpsr |= CPSR_T;
}
HLE_STUB("exthp_java_alloc", hle_java_alloc, 0);

/* ElfPack's "is it a RAM pointer" tests (patches/ramheap_EL71v45.vkp: top nibble A -> 80000000..AFFFFFFF), kept in
 * place at run time in big mode: they sit in the flash block A0040000-A007FFFF that also holds EELITE, and the
 * firmware's EELITE housekeeping rewrites that block from its other copy (phone 2026-12-12: after the first EELITE
 * write of a session the image patch was gone from the working copy; the fix is re-written at the next poll). */
static const struct { uint32_t a, old[3], neu[3]; } epfix[] = {
    { 0xA00788D4u, { 0xE1A00E25u, 0xE350000Au, 0x1A000006u }, { 0xE2450102u, 0xE3500203u, 0x2A000006u } },  /* LGP/char* */
    { 0xA007A978u, { 0xE1A00E24u, 0xE350000Au, 0x1A00000Eu }, { 0xE2440102u, 0xE3500203u, 0x2A00000Eu } },  /* pic/path */
};
static unsigned n_epfix;
static void fix_elfpack(void)
{
    static int fd = -2;
    if (fd == -2) {
        const char *w = flash_work_path();
        fd = w ? open(w, O_RDWR | O_CLOEXEC) : -1;
        if (fd < 0) LOGW("exthp", "ElfPack pointer-test fix: no writable flash working copy");
    }
    if (fd < 0) return;
    for (unsigned i = 0; i < ARRAY_SIZE(epfix); i++) {
        uint32_t w[3];
        if (pread(fd, w, sizeof w, epfix[i].a - FLASH_BASE) != (ssize_t)sizeof w || memcmp(w, epfix[i].old, sizeof w)) continue;
        if (pwrite(fd, epfix[i].neu, sizeof w, epfix[i].a - FLASH_BASE) != (ssize_t)sizeof w) continue;
        if (mem_readable(epfix[i].a, 12)) __builtin___clear_cache((char *)(uintptr_t)epfix[i].a, (char *)(uintptr_t)epfix[i].a + 12);
        if (!n_epfix++ || log_once(0x4558500000000000ull | n_epfix))
            LOGI("exthp", "ElfPack pointer test at %08x widened to 80000000-AFFFFFFF (big ELF heap; working copy had the "
                 "original, fix #%u)", epfix[i].a, n_epfix);
    }
}

/* Runs every 1 ms until ElfPack's RAM library is patched (+3 s), then every 5 s: ElfPack builds its RAM library and the RW data
 * (A12EBBC8 -> A8F6240C..) is copied early in boot, the Java heap is reserved ~1-3 s later (once). */
static void poke(void *o)
{
    /* 1 ms until ElfPack's RAM library table has been seen (+3 s), then 5 s.  ElfPack may build that table from
     * 4:\ZBin\swi.blib (original firmware entries, not our slots) and start its daemons right after: a daemon that
     * mallocs in that gap got the firmware heap (phone 2026-12-12, ramtest: 8 MB).  Gives up the fast poll at 120 s. */
    static uint64_t t0, t_tbl;
    static unsigned fast_n;
    static bool slow;
    (void)o;
    uint64_t now = host_now_ns();
    if (!t0) t0 = now;
    if (!slow && ((t_tbl && now - t_tbl > 3000000000ull) || now - t0 > 120000000000ull)) {
        slow = true;
        htimer_periodic_at(poke_timer, now + 5000000000ull, 5000000000ull);
    }
    map_l1(false);
    if (big && (slow || now - t0 < 50000000ull || !(++fast_n % 1000))) fix_elfpack();   /* ~1/s in the fast phase */
    uint32_t t = W(SWILIB_PTR);
    if (t && mem_writable(t, 0x400)) {
        if (t != lib_tbl) LOGI("exthp", "ElfPack library table at %08x: malloc/mfree/calloc/realloc/GetFreeRamAvail -> ext heap", t);
        if (!t_tbl) t_tbl = now;
        lib_tbl = t;
        for (unsigned i = 0; i < ARRAY_SIZE(lib_ent); i++) {
            uint32_t a = t + 4 * lib_ent[i].swi, v = hle_slot_addr(lib_ent[i].slot);
            if (W(a) != v) { W(a) = v; lib_pokes++; }
        }
    }
    if (java_bytes && (W(JH_MAX) != java_bytes || W(JH_CAP) != java_bytes || W(JH_RES) != java_bytes + 0x8080u)) {
        LOGI("exthp", "Java HeapCapacity/max/reservation %u/%u/%u kB -> %u kB", W(JH_CAP) >> 10, W(JH_MAX) >> 10,
             W(JH_RES) >> 10, java_bytes >> 10);
        W(JH_MAX) = java_bytes;
        W(JH_CAP) = java_bytes;
        W(JH_RES) = java_bytes + 0x8080u;
    }
}

/* Before main(), threads and large host mallocs: claim the windows (PROT_NONE) so the kernel's top-down mmap never
 * puts host memory there (same reason as mem.c mem_reserve_early); exthp_init maps over them with MAP_FIXED. */
static unsigned char reserved[EXTHP_NAR];
static uint32_t reserved_sz[EXTHP_NAR];
uint32_t exthp_early_end(uint32_t addr)          /* mem.c: these PROT_NONE placeholders are ours, not a collision */
{
    for (int i = 0; i < EXTHP_NAR; i++)
        if (reserved[i] && addr - exthp_lo[i] < reserved_sz[i]) return exthp_lo[i] + reserved_sz[i];
    return 0;
}
__attribute__((constructor(102))) static void exthp_reserve_early(void)
{
    const char *e = getenv("EL71_EXTHEAP_MB");
    unsigned left = e ? (unsigned)atoi(e) << 20 : 0;
    if (left && mode_big()) {                    /* the whole address range of both arenas, PROT_NONE */
        for (int i = 0; i < EXTHP_NAR; i++) {
            void *p = mmap((void *)(uintptr_t)big_lo[i], big_max[i], PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS |
                           MAP_NORESERVE | MAP_FIXED_NOREPLACE, -1, 0);
            if (p == (void *)(uintptr_t)big_lo[i]) { reserved[i] = 1; reserved_sz[i] = big_max[i]; exthp_lo[i] = big_lo[i]; }
            else if (p != MAP_FAILED) munmap(p, big_max[i]);
        }
        return;
    }
    for (int i = 0; i < EXTHP_NAR && left; i++) {
        uint32_t size = left < win_max[i] ? left : win_max[i];
        void *p = mmap((void *)(uintptr_t)exthp_lo[i], size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE |
                       MAP_FIXED_NOREPLACE, -1, 0);
        if (p == (void *)(uintptr_t)exthp_lo[i]) { reserved[i] = 1; reserved_sz[i] = size; }
        else if (p != MAP_FAILED) munmap(p, size);
        left -= size;
    }
}

static int exthp_init_big(void)
{
    const char *v = getenv("EL71_EXTHEAP_RESERVE_MB");
    if (v && *v) reserve_bytes = (int64_t)atoi(v) << 20;
    v = getenv("EL71_EXTHEAP_MAX_MB");
    if (v && *v) cap_bytes = (uint32_t)atoi(v) << 20;
    unsigned ok = 0;
    for (int i = 0; i < EXTHP_NAR; i++) {
        win_max[i] = big_max[i];
        if (!reserved[i]) {                      /* constructor could not claim it: try once more, else skip */
            void *p = mmap((void *)(uintptr_t)big_lo[i], big_max[i], PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS |
                           MAP_NORESERVE | MAP_FIXED_NOREPLACE, -1, 0);
            if (p != (void *)(uintptr_t)big_lo[i]) {
                LOGW("exthp", "cannot reserve %08x-%08x (%s): arena %d skipped", big_lo[i], big_lo[i] + big_max[i],
                     p == MAP_FAILED ? strerror(errno) : "address in use", i);
                if (p != MAP_FAILED) munmap(p, big_max[i]);
                exthp_lo[i] = 0;
                continue;
            }
            reserved[i] = 1;
            reserved_sz[i] = big_max[i];
        }
        exthp_lo[i] = big_lo[i];
        ok++;
    }
    for (int i = 0; i < EXTHP_NAR && ok; i++)    /* first 4 MB now: exthp_size != 0 is the "on" flag everywhere */
        if (exthp_lo[i] && !mprotect((void *)(uintptr_t)exthp_lo[i], GROW_STEP, PROT_READ | PROT_WRITE | PROT_EXEC)) {
            mem_note(exthp_lo[i], GROW_STEP, PROT_READ | PROT_WRITE | PROT_EXEC, i ? "exthp1" : "exthp0");
            arena_add(i, GROW_STEP);
            break;
        }
    if (!exthp_size) { LOGW("exthp", "big ELF heap: no address space, off"); return -1; }
    uint32_t ma = memavail_kb();
    LOGI("exthp", "big ELF heap: arenas %08x-%08x + %08x-%08x (%u MB address space, grows on demand), keeps %u MB "
         "MemAvailable for Linux (now %u MB), cap %u MB (0 = none); ELFs can get %u MB now", exthp_lo[0],
         exthp_lo[0] + win_max[0], exthp_lo[1], exthp_lo[1] + win_max[1], (win_max[0] + win_max[1]) >> 20,
         (unsigned)(reserve_bytes >> 20), ma >> 10, cap_bytes >> 20, ext_avail() >> 20);
    return 0;
}

static int exthp_init(void)
{
    const char *e = getenv("EL71_EXTHEAP_MB");
    unsigned mb = e ? (unsigned)atoi(e) : 0;
    if (!mb) return 0;
    unsigned left = mb << 20;
    big = mode_big();
    if (big && exthp_init_big()) {               /* no address space: fall back to the old windows */
        LOGW("exthp", "big ELF heap unavailable: falling back to EL71_EXTHEAP_MODE=windows (%u MB)", mb < 87 ? mb : 87);
        big = false;
        static const uint32_t wlo[EXTHP_NAR] = { 0xA9100000u, 0xAD800000u };
        for (int i = 0; i < EXTHP_NAR; i++) {
            if (reserved[i]) munmap((void *)(uintptr_t)big_lo[i], big_max[i]);
            reserved[i] = 0;
            exthp_lo[i] = wlo[i];
            exthp_sz[i] = 0;
        }
        win_max[0] = 0xAC000000u - 0xA9100000u;
        win_max[1] = 0xB0000000u - 0xAD800000u;
    }
    for (int i = 0; i < EXTHP_NAR && left && !big; i++) {
        uint32_t size = left < win_max[i] ? left : win_max[i], lo = exthp_lo[i];
        void *p = mmap((void *)(uintptr_t)lo, size, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS |
                       MAP_NORESERVE | (reserved[i] ? MAP_FIXED : MAP_FIXED_NOREPLACE), -1, 0);
        if (p != (void *)(uintptr_t)lo) {
            LOGW("exthp", "cannot map %u kB at %08x (%s): window skipped", size >> 10, lo,
                 p == MAP_FAILED ? strerror(errno) : "landed elsewhere");
            if (p != MAP_FAILED) munmap(p, size);
            continue;
        }
        mem_note(lo, size, PROT_READ | PROT_WRITE | PROT_EXEC, i ? "exthp1" : "exthp0");
        exthp_sz[i] = size;
        uint32_t end = lo + size - HDR;
        W(end) = HDR | USED;                     /* sentinel */
        W(end + 4) = EXTHP_MAGIC;
        set_free(lo, size - HDR);
        W(lo + 12) = 0;                          /* no block below */
        list_add(lo);
        free_bytes += size - HDR;
        exthp_size += size;
        left -= size;
    }
    hle_bind_fn(SLOT_MALLOC, (void *)hle_ext_malloc, 0, "exthp_malloc");
    hle_bind_fn(SLOT_MFREE, (void *)hle_ext_mfree, 0, "exthp_mfree");
    hle_bind_fn(SLOT_CALLOC, (void *)hle_ext_calloc, 0, "exthp_calloc");
    hle_bind_fn(SLOT_REALLOC, (void *)hle_ext_realloc, 0, "exthp_realloc");
    hle_bind_fn(SLOT_FREERAM, (void *)hle_ext_freeram, 0, "exthp_freeram");
    const char *j = getenv("EL71_JAVAHEAP_MB");
    unsigned jmb = j ? (unsigned)atoi(j) : 0;
    const char *ej = getenv("EL71_EXTHP_JAVA");
    if (jmb && ej && !strcmp(ej, "0")) { LOGW("exthp", "EL71_JAVAHEAP_MB ignored: EL71_EXTHP_JAVA=0"); jmb = 0; }
    if (jmb && W(JH_ALLOC) != 0xE51FF004u)
        LOGW("exthp", "EL71_JAVAHEAP_MB ignored: the image has no hle.tsv row A0B38068 exthp_java_alloc");
    else if (jmb && (jmb << 20) + 0x100000u < win_max[0] && (big || (jmb << 20) + 0x100000u <= exthp_size))
        java_bytes = jmb << 20;
    poke_timer = htimer_new("exthp", poke, NULL);
    htimer_periodic_at(poke_timer, host_now_ns() + 1000000ull, 1000000ull);
    if (!big)
        LOGI("exthp", "ELF heap %u MB (windows): %08x-%08x + %08x-%08x (malloc/mfree/calloc/realloc/GetFreeRamAvail of RAM code)",
             exthp_size >> 20, exthp_lo[0], exthp_lo[0] + exthp_sz[0], exthp_lo[1], exthp_lo[1] + exthp_sz[1]);
    return 0;
}

static void exthp_fini(void)
{
    if (exthp_size)
        LOGI("exthp", "%llu allocs, %llu frees (%llu by firmware mfree), %llu failed; used %u kB, peak %u kB, "
             "free %u kB; %llu trims; library table %08x (%u pokes)", (unsigned long long)n_alloc, (unsigned long long)n_free,
             (unsigned long long)n_fwfree, (unsigned long long)n_fail, used_bytes >> 10, peak_bytes >> 10,
             free_bytes >> 10, (unsigned long long)n_trim, lib_tbl, lib_pokes);
    if (exthp_size && big)
        LOGI("exthp", "big heap: grown to %u kB (%llu steps), %llu mallocs refused by the memory budget, lowest "
             "GetFreeRamAvail %u kB, last MemAvailable %u kB, arena resident %u kB, %llu budget refreshes",
             exthp_size >> 10, (unsigned long long)n_grow, (unsigned long long)n_budget_fail,
             min_headroom_kb == ~0u ? 0 : min_headroom_kb, last_memavail_kb, last_resident_kb,
             (unsigned long long)n_refresh);
}

EL71_DEVICE(exthp, .init = exthp_init, .fini = exthp_fini, .prio = 160);
