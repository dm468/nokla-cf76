/* dev.h — MMIO device registry and device auto-registration.
 *
 * Interface = QEMU MemoryRegionOps (read(opaque, off, size) / write(opaque, off, val, size)), so pmb887x-emu
 * models port with a thin shim (DESIGN §4.4).  The SIGSEGV handler decodes the faulting load/store and calls
 * bus_read/bus_write (decode.h), which look up the region here.  size is 1, 2 or 4; off is relative to base.
 * Mirrors F8000000..FFFFFFFF are folded to F0000000.. (addr & ~0x08000000) before lookup.
 * Unknown addresses >= MMIO_LO: read 0, write ignored, logged once per (pc, addr) as "mmio unknown".
 *
 * Devices register WITHOUT editing main.c: put in your runner/src/dev/foo.c
 *
 *     static int foo_init(void) { mmio_map(0xF4D00000, 0x100, &foo_ops, &foo_state, "keypad"); return 0; }
 *     EL71_DEVICE(keypad, .init = foo_init, .prio = 50);
 *
 * dev_init_all() (main.c) calls every init in ascending prio (then name) order.  The Makefile picks up
 * every .c in src/dev automatically.  All device callbacks run on thread F (trap handler or timer callback context).
 */
#pragma once
#include "el71.h"

typedef struct mmio_ops {
    uint32_t (*read)(void *opaque, uint32_t off, unsigned size);
    void (*write)(void *opaque, uint32_t off, uint32_t val, unsigned size);
} mmio_ops_t;

typedef struct mmio_region {
    uint32_t base, size;
    const mmio_ops_t *ops;
    void *opaque;
    const char *name;
    uint64_t nread, nwrite;     /* access counters (dumped at exit) */
} mmio_region_t;

/* Register [base, base+size).  Overlaps with an existing region are rejected (returns -1, logs).  Regions may
 * also cover mapped-but-protected guest memory (e.g. B0 flash alias writes, A9000000), since any faulting
 * address is looked up here. */
int mmio_map(uint32_t base, uint32_t size, const mmio_ops_t *ops, void *opaque, const char *name);
int mmio_unmap(uint32_t base);
const mmio_region_t *mmio_find(uint32_t addr);   /* after mirror folding */
uint32_t mmio_fold(uint32_t addr);               /* F8..FF -> F0..F7 */
void mmio_dump_stats(int lvl);

/* Convenience: plain register file (reads return last written value, initial 0).  Returns the backing words
 * so the owner can preset/inspect them.  Optional write hook sees every write after it is stored. */
uint32_t *mmio_map_regfile(uint32_t base, uint32_t size, const char *name,
                           void (*on_write)(uint32_t off, uint32_t val, unsigned size));

/* ---- auto registration (linker section "el71_dev") ---- */
typedef struct el71_device {
    const char *name;
    int prio;                  /* lower first; 0..99 core, 100+ boards/hacks */
    int (*init)(void);         /* != 0 -> die */
    void (*reset)(void);       /* optional */
    void (*fini)(void);        /* optional, at exit */
} el71_device_t;

#define EL71_DEVICE(id, ...)                                                                                  \
    static const el71_device_t el71_dev_##id __attribute__((used, section("el71_dev"), aligned(4))) = {        \
        .name = #id, __VA_ARGS__ }

void dev_init_all(void);
void dev_reset_all(void);
void dev_fini_all(void);
void dev_list(int lvl);
