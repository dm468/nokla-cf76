/* mem.c — mmap layout of guest memory (DESIGN §2.2). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include "mem.h"
#include "log.h"
#include "trap.h"

int mem_sdram_fd = -1;
int mem_flash_fd = -1;
uint32_t mem_flash_len;
uint8_t itcm_shadow[ITCM_SIZE + DTCM_SIZE] __attribute__((aligned(8)));
uint32_t lowshadow_limit = ITCM_SIZE;

#define MAX_REGIONS 64
static mem_region_t regions[MAX_REGIONS];
static int nregions;

extern char __executable_start[], etext[];
bool host_pc(uint32_t pc) { return pc >= (uint32_t)(uintptr_t)__executable_start && pc < (uint32_t)(uintptr_t)etext; }

void mem_note(uint32_t base, uint32_t size, int prot, const char *name)
{
    for (int i = 0; i < nregions; i++)
        if (regions[i].base == base) { regions[i].size = size; regions[i].prot = prot; regions[i].name = name; return; }
    if (nregions == MAX_REGIONS) die("mem: too many regions");
    regions[nregions++] = (mem_region_t){ base, size, prot, name };
}

const mem_region_t *mem_find(uint32_t addr)
{
    for (int i = 0; i < nregions; i++)
        if (addr - regions[i].base < regions[i].size) return &regions[i];
    return NULL;
}

/* per-page protection where the shadow MMU (mmu.c) overrides a region (VM window, remapped pages); -1 = none */
int mmu_host_prot(uint32_t addr) __attribute__((weak));

static bool mem_has(uint32_t addr, unsigned len, int prot)
{
    while (len) {
        int pp = mmu_host_prot ? mmu_host_prot(addr) : -1;
        if (pp >= 0) {
            if ((pp & prot) != prot) return false;
            uint32_t room = 0x1000 - (addr & 0xFFF);
            if (room >= len) return true;
            addr += room;
            len -= room;
            continue;
        }
        const mem_region_t *m = mem_find(addr);
        if (!m || (m->prot & prot) != prot) return false;
        uint32_t room = m->base + m->size - addr;
        if (room >= len) return true;
        addr += room;
        len -= room;
    }
    return true;
}
bool mem_readable(uint32_t addr, unsigned len) { return mem_has(addr, len, PROT_READ); }
bool mem_writable(uint32_t addr, unsigned len) { return mem_has(addr, len, PROT_WRITE); }

int mem_protect(uint32_t base, uint32_t size, int prot)
{
    if (mprotect((void *)(uintptr_t)base, size, prot)) return -1;
    const mem_region_t *m = mem_find(base);
    if (m && m->base == base && m->size == size) ((mem_region_t *)m)->prot = prot;
    else mem_note(base, size, prot, m ? m->name : "?");
    return 0;
}

/* --- collision check against what the process already has (static ELF, stack, vdso, qemu's own maps) --- */
static struct { uint32_t lo, hi; } existing[256];
static int nexisting;

static void read_maps(void)
{
    nexisting = 0;
    FILE *f = fopen("/proc/self/maps", "r");
    if (!f) { LOGW("mem", "no /proc/self/maps: skipping collision check"); return; }
    char line[512];
    while (fgets(line, sizeof line, f) && nexisting < (int)ARRAY_SIZE(existing)) {
        unsigned long lo, hi;
        if (sscanf(line, "%lx-%lx", &lo, &hi) == 2) {
            existing[nexisting].lo = lo;
            existing[nexisting].hi = hi > 0xFFFFFFFFul ? 0xFFFFFFFFu : hi;
            nexisting++;
        }
    }
    fclose(f);
}

/* Early reservation (2026-12-07): before main(), threads and large mallocs, claim the guest windows with PROT_NONE
 * placeholders so the kernel's top-down mmap allocator can never put host memory there (on the phone ~1 start in 3
 * died with "flash-b0 collides ..."). map_fixed() later replaces them with MAP_FIXED; check_free() ignores them. */
static const struct { uint32_t base, size; } early_res[] = {
    { FLASH_BASE, FLASH_SIZE }, { FLASH_ALIAS, FLASH_SIZE }, { SDRAM_BASE, SDRAM_SIZE },
    { 0xA9000000u, 0x00010000u }, { VMWIN_BASE, VMWIN_SIZE },
};
static unsigned char early_ok[ARRAY_SIZE(early_res)];

__attribute__((constructor(101))) static void mem_reserve_early(void)
{
    for (unsigned i = 0; i < ARRAY_SIZE(early_res); i++) {
        void *want = (void *)(uintptr_t)early_res[i].base;
        void *p = mmap(want, early_res[i].size, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
        if (p == want) early_ok[i] = 1;                 /* hint honoured: the window is ours */
        else if (p != MAP_FAILED) munmap(p, early_res[i].size);   /* landed elsewhere: give it back */
    }
}

/* end of the dev/exthp.c early reservation that covers addr, or 0 (EL71_EXTHEAP_MB; weak: absent in tests) */
uint32_t exthp_early_end(uint32_t addr) __attribute__((weak));

/* [lo,hi) covered by the union of our reservations (adjacent ones show up merged in /proc/self/maps) */
static int in_early_res(uint32_t lo, uint32_t hi)
{
    uint64_t cur = lo;
    while (cur < hi) {
        int adv = 0;
        uint32_t xe = exthp_early_end ? exthp_early_end((uint32_t)cur) : 0;
        if (xe) { cur = xe; continue; }
        for (unsigned i = 0; i < ARRAY_SIZE(early_res); i++) {
            uint64_t b = early_res[i].base, e = b + early_res[i].size;
            if (early_ok[i] && cur >= b && cur < e) { cur = e; adv = 1; break; }
        }
        if (!adv) return 0;
    }
    return 1;
}

static void check_free(uint32_t base, uint32_t size, const char *name)
{
    uint64_t lo = base, hi = (uint64_t)base + size;
    for (int i = 0; i < nexisting; i++)
        if (lo < existing[i].hi && existing[i].lo < hi && !in_early_res(existing[i].lo, existing[i].hi))
            die("mem: %s [%08x,%08llx) collides with existing mapping %08x-%08x (see /proc/self/maps)", name, base,
                (unsigned long long)hi, existing[i].lo, existing[i].hi);
}

void mem_dump_maps(int lvl)
{
    FILE *f = fopen("/proc/self/maps", "r");
    if (!f) return;
    char line[512];
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\n")] = 0;
        log_msg(lvl, "maps", "%s", line);
    }
    fclose(f);
}

static void *map_fixed(uint32_t base, uint32_t size, int prot, int flags, int fd, off_t off, const char *name)
{
    check_free(base, size, name);
    void *p = mmap((void *)(uintptr_t)base, size, prot, flags | MAP_FIXED, fd, off);
    if (p == MAP_FAILED) die("mem: mmap %s @%08x+%x: %s", name, base, size, strerror(errno));
    if ((uintptr_t)p != base) die("mem: mmap %s landed at %p", name, p);
    mem_note(base, size, prot, name);
    LOGD("mem", "mapped %-12s %08x-%08x prot=%d", name, base, base + size, prot);
    return p;
}

void *mem_map_anon(uint32_t base, uint32_t size, int prot, const char *name)
{
    read_maps();
    return map_fixed(base, size, prot, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0, name);
}

/* A9000000: unknown 4 pages.  PROT_NONE until first touch: log who touches it, then make it RW. */
static int a9_fault(cpu_regs_t *r, uint32_t addr, bool is_exec)
{
    if (is_exec) return TRAP_UNHANDLED;
    LOGW("mem", "first access to A9000000 window: addr=%08x pc=%08x -> RW from now on", addr, r->r[15]);
    mem_protect(A9_BASE, A9_SIZE, PROT_READ | PROT_WRITE);
    return TRAP_RETRY;
}

int mem_init(const char *image)
{
    read_maps();
    check_free(DTCM_BASE, DTCM_SIZE, "dtcm");
    void *d = mmap((void *)DTCM_BASE, DTCM_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
    if (d == (void *)DTCM_BASE) mem_note(DTCM_BASE, DTCM_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, "dtcm");
    else {
        lowshadow_limit = DTCM_BASE + DTCM_SIZE;
        LOGW("mem", "DTCM 0x2000 not mappable (%s; qemu-arm uses host vm.mmap_min_addr): shadowed, every access traps",
             strerror(errno));
    }
    map_fixed(SRAM_BASE, SRAM_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0, "sram");
    map_fixed(BROM_BASE, 0x10000, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0, "brom");
    map_fixed(HOST_SHARED, 0x1000, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0, "hostshared");

    mem_sdram_fd = syscall(SYS_memfd_create, "el71-sdram", 1 /* MFD_CLOEXEC */);
    if (mem_sdram_fd < 0) die("mem: memfd_create: %s", strerror(errno));
    if (ftruncate(mem_sdram_fd, SDRAM_SIZE)) die("mem: ftruncate sdram: %s", strerror(errno));
    map_fixed(SDRAM_BASE, SDRAM_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_SHARED, mem_sdram_fd, 0, "sdram");

    map_fixed(A9_BASE, A9_SIZE, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0, "a9");
    trap_register_fault(A9_BASE, A9_BASE + A9_SIZE, a9_fault);
    map_fixed(VMWIN_BASE, VMWIN_SIZE, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0, "vmwin");

    if (image) {
        mem_flash_fd = open(image, O_RDONLY | O_CLOEXEC);
        if (mem_flash_fd < 0) die("mem: %s: %s", image, strerror(errno));
        struct stat st;
        fstat(mem_flash_fd, &st);
        if (st.st_size < 0x100000) die("mem: %s too small (%lld bytes)", image, (long long)st.st_size);
        mem_flash_len = st.st_size > FLASH_SIZE ? FLASH_SIZE : (uint32_t)st.st_size;
        mem_flash_len &= ~0xFFFu;
        map_fixed(FLASH_BASE, mem_flash_len, PROT_READ | PROT_EXEC, MAP_SHARED, mem_flash_fd, 0, "flash");
        map_fixed(FLASH_ALIAS, mem_flash_len, PROT_READ, MAP_SHARED, mem_flash_fd, 0, "flash-b0");
        LOGI("mem", "image %s: %u bytes at A0000000 (RX shared) + B0000000 (R)", image, mem_flash_len);
    }
    /* ITCM: never mapped; shadow buffer starts zeroed (firmware copies its vectors in during init). */
    return 0;
}
