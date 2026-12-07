/* mmio.c — MMIO region registry + device auto-registration (dev.h). */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include "dev.h"
#include "log.h"

#define MAX_MMIO 256
static mmio_region_t regs[MAX_MMIO];   /* sorted by base */
static int nregs;
static const mmio_region_t *last_hit;

/* F8..FF fold to F0..F7 only where no region is registered at the address itself: the firmware MMU maps real
 * windows there (MMICIF F8000000, F9/FA/FB000000, C §1), which T6a registers (dev/misc_periph.c). */
uint32_t mmio_fold(uint32_t addr) { return addr >= 0xF8000000u && !mmio_find(addr) ? addr & ~0x08000000u : addr; }

int mmio_map(uint32_t base, uint32_t size, const mmio_ops_t *ops, void *opaque, const char *name)
{
    if (!size || (uint64_t)base + size > 0x100000000ull) { LOGE("mmio", "%s: bad range %08x+%x", name, base, size); return -1; }
    for (int i = 0; i < nregs; i++)
        if (base < regs[i].base + regs[i].size && regs[i].base < base + size) {
            LOGE("mmio", "%s [%08x+%x] overlaps %s [%08x+%x]", name, base, size, regs[i].name, regs[i].base, regs[i].size);
            return -1;
        }
    if (nregs == MAX_MMIO) die("mmio: too many regions");
    int i = nregs;
    while (i > 0 && regs[i - 1].base > base) { regs[i] = regs[i - 1]; i--; }
    regs[i] = (mmio_region_t){ .base = base, .size = size, .ops = ops, .opaque = opaque, .name = name };
    nregs++;
    last_hit = NULL;
    LOGD("mmio", "map %-12s %08x-%08x", name, base, base + size - 1);
    return 0;
}

int mmio_unmap(uint32_t base)
{
    for (int i = 0; i < nregs; i++)
        if (regs[i].base == base) {
            memmove(&regs[i], &regs[i + 1], (nregs - i - 1) * sizeof regs[0]);
            nregs--;
            last_hit = NULL;
            return 0;
        }
    return -1;
}

const mmio_region_t *mmio_find(uint32_t addr)
{
    const mmio_region_t *h = last_hit;
    if (h && addr - h->base < h->size) return h;
    int lo = 0, hi = nregs - 1;
    while (lo <= hi) {
        int mid = (lo + hi) >> 1;
        if (addr < regs[mid].base) hi = mid - 1;
        else if (addr - regs[mid].base >= regs[mid].size) lo = mid + 1;
        else return last_hit = &regs[mid];
    }
    return NULL;
}

void mmio_dump_stats(int lvl)
{
    for (int i = 0; i < nregs; i++)
        if (regs[i].nread || regs[i].nwrite)
            log_msg(lvl, "mmio", "%-14s %08x  reads %10llu  writes %10llu", regs[i].name, regs[i].base,
                    (unsigned long long)regs[i].nread, (unsigned long long)regs[i].nwrite);
}

/* ---- register file helper ---- */
typedef struct regfile {
    uint32_t *w;
    uint32_t size;
    void (*on_write)(uint32_t, uint32_t, unsigned);
} regfile_t;

static uint32_t rf_read(void *o, uint32_t off, unsigned size)
{
    regfile_t *rf = o;
    uint32_t v = rf->w[off >> 2];
    return size == 4 ? v : (v >> ((off & 3) * 8)) & (size == 2 ? 0xFFFF : 0xFF);
}

static void rf_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    regfile_t *rf = o;
    uint32_t *p = &rf->w[off >> 2];
    if (size == 4) *p = val;
    else {
        unsigned sh = (off & 3) * 8;
        uint32_t m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
        *p = (*p & ~m) | ((val << sh) & m);
    }
    if (rf->on_write) rf->on_write(off, val, size);
}

static const mmio_ops_t rf_ops = { rf_read, rf_write };

uint32_t *mmio_map_regfile(uint32_t base, uint32_t size, const char *name,
                           void (*on_write)(uint32_t off, uint32_t val, unsigned size))
{
    regfile_t *rf = calloc(1, sizeof *rf);
    rf->size = (size + 3) & ~3u;
    rf->w = calloc(rf->size / 4, 4);
    rf->on_write = on_write;
    if (mmio_map(base, size, &rf_ops, rf, name)) { free(rf->w); free(rf); return NULL; }
    return rf->w;
}

/* ---- auto registration ---- */
extern const el71_device_t __start_el71_dev[] __attribute__((weak));
extern const el71_device_t __stop_el71_dev[] __attribute__((weak));

static const el71_device_t **sorted_devs(int *n)
{
    int cnt = (int)(__stop_el71_dev - __start_el71_dev);
    if (!__start_el71_dev) cnt = 0;
    const el71_device_t **v = calloc(cnt + 1, sizeof *v);
    for (int i = 0; i < cnt; i++) v[i] = &__start_el71_dev[i];
    for (int i = 1; i < cnt; i++)   /* insertion sort by (prio, name) */
        for (int j = i; j > 0; j--) {
            const el71_device_t *a = v[j - 1], *b = v[j];
            if (a->prio < b->prio || (a->prio == b->prio && strcmp(a->name, b->name) <= 0)) break;
            v[j - 1] = b; v[j] = a;
        }
    *n = cnt;
    return v;
}

void dev_init_all(void)
{
    int n;
    const el71_device_t **v = sorted_devs(&n);
    for (int i = 0; i < n; i++) {
        LOGD("dev", "init %s (prio %d)", v[i]->name, v[i]->prio);
        if (v[i]->init && v[i]->init()) die("dev: init of %s failed", v[i]->name);
    }
    LOGI("dev", "%d devices initialised, %d MMIO regions", n, nregs);
    free(v);
}

void dev_reset_all(void)
{
    int n;
    const el71_device_t **v = sorted_devs(&n);
    for (int i = 0; i < n; i++) if (v[i]->reset) v[i]->reset();
    free(v);
}

void dev_fini_all(void)
{
    int n;
    const el71_device_t **v = sorted_devs(&n);
    for (int i = n - 1; i >= 0; i--) if (v[i]->fini) v[i]->fini();
    free(v);
}

void dev_list(int lvl)
{
    int n;
    const el71_device_t **v = sorted_devs(&n);
    for (int i = 0; i < n; i++) log_msg(lvl, "dev", "device %-16s prio %d", v[i]->name, v[i]->prio);
    for (int i = 0; i < nregs; i++)
        log_msg(lvl, "dev", "mmio %08x-%08x %s", regs[i].base, regs[i].base + regs[i].size - 1, regs[i].name);
    free(v);
}
