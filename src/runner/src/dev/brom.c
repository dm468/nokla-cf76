/* dev/brom.c — boot ROM window 0x00400000 (PROT_NONE reserve in mem.c): every access is logged once per
 * (pc, addr) and reads return 0.  Also the smallest example of a device module (EL71_DEVICE + mmio_map). */
#include "dev.h"
#include "decode.h"
#include "log.h"

static uint32_t brom_read(void *o, uint32_t off, unsigned size)
{
    (void)o;
    if (log_once(((uint64_t)bus_cur_pc << 32) | (BROM_BASE + off)))
        LOGW("brom", "read%u %08x pc=%08x -> 0", size * 8, BROM_BASE + off, bus_cur_pc);
    return 0;
}

static void brom_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    (void)o;
    if (log_once(((uint64_t)bus_cur_pc << 32) | (BROM_BASE + off) | 1))
        LOGW("brom", "write%u %08x <- %08x pc=%08x (ignored)", size * 8, BROM_BASE + off, val, bus_cur_pc);
}

static const mmio_ops_t brom_ops = { brom_read, brom_write };

static int brom_init(void) { return mmio_map(BROM_BASE, 0x10000, &brom_ops, NULL, "brom"); }

EL71_DEVICE(brom, .init = brom_init, .prio = 90);
