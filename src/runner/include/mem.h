/* mem.h — process memory layout (DESIGN §2.2): mmap of guest regions at native addresses.
 * mem_init() checks /proc/self/maps for collisions first (no MAP_FIXED_NOREPLACE on 4.9) and dies on overlap.
 * Every region the runner maps is recorded; mem_find() answers "is this guest address backed by host memory".
 * Ranges never mapped (ITCM 0..0x1FFF, >= 0xBF000000, PROT_NONE reserves) fault and go through trap.c. */
#pragma once
#include "el71.h"

typedef struct mem_region {
    uint32_t base, size;
    int prot;              /* current PROT_* (kept in sync by mem_protect) */
    const char *name;
} mem_region_t;

/* image may be NULL (tests): then flash/alias are not mapped. */
int mem_init(const char *image);
const mem_region_t *mem_find(uint32_t addr);       /* NULL if not mapped by us */
bool mem_readable(uint32_t addr, unsigned len);
bool mem_writable(uint32_t addr, unsigned len);

/* add/replace a region record after a mapping done elsewhere (mmu.c, tests) */
void mem_note(uint32_t base, uint32_t size, int prot, const char *name);
int  mem_protect(uint32_t base, uint32_t size, int prot);   /* mprotect + bookkeeping */

/* map anon memory at a fixed guest address (dies on failure) and record it */
void *mem_map_anon(uint32_t base, uint32_t size, int prot, const char *name);

extern int mem_sdram_fd;       /* memfd backing SDRAM A8000000 (16 MB); mmu.c maps VM pages from it */
extern int mem_flash_fd;       /* image file (O_RDONLY here; flash model may reopen a working copy) */
extern uint32_t mem_flash_len; /* bytes of image mapped */

/* Low shadow buffer: guest data accesses to ITCM 0..0x1FFF always go here.  DTCM 0x2000..0x3FFF is a real
 * mapping on the phone; where the host refuses it (qemu-arm honours the PC's vm.mmap_min_addr=65536 -> EPERM)
 * DTCM is shadowed here too (every access traps; slower but same semantics): lowshadow_limit = 0x4000. */
extern uint8_t itcm_shadow[ITCM_SIZE + DTCM_SIZE];
extern uint32_t lowshadow_limit;   /* 0x2000, or 0x4000 when DTCM is shadowed */

void mem_dump_maps(int lvl);   /* /proc/self/maps to the log */
