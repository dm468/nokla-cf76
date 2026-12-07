/* dev/vic.c — PMB8876 VIC F2800000 (vic.h), ported from pmb887x-emu vic.c (GPL-2.0).  M1-T5.
 * Thread F only, except vic_pending() which thread H may read (single int). */
#include <stdio.h>
#include <string.h>
#include "vic.h"
#include "irq.h"
#include "dev.h"
#include "log.h"
#include "decode.h"
#include "cpu_regs.h"

#define VIC_FRAME_DEPTH 15

static struct {
    uint8_t prio[VIC_NLINES];
    bool fiq[VIC_NLINES];
    bool level[VIC_NLINES];
    bool hold[VIC_NLINES];          /* host-side gate (irqdeliver.c tick gate), not a hardware feature */
    uint32_t fiq_con, irq_con;
    volatile int pending_irq;
    int pending_fiq;
    struct { uint8_t irq, prio; } irq_frames[VIC_FRAME_DEPTH], fiq_frames[VIC_FRAME_DEPTH];
    uint8_t irq_depth, fiq_depth;
    uint64_t taken[VIC_NLINES];
    uint32_t lvl_bits[(VIC_NLINES + 31) / 32];   /* level[] as a bitmap: find_pending only visits raised lines */
} vic;

static void set_level(unsigned n, bool l)
{
    vic.level[n] = l;
    if (l) vic.lvl_bits[n / 32] |= 1u << (n % 32);
    else vic.lvl_bits[n / 32] &= ~(1u << (n % 32));
}

static uint32_t irq_mask_prio(void)
{
    if (vic.irq_depth) return vic.irq_frames[vic.irq_depth - 1].prio;
    return (vic.irq_con & VIC_IRQ_CON_MASK_PRIORITY) >> VIC_IRQ_CON_MASK_PRIORITY_SHIFT;
}
static uint32_t fiq_mask_prio(void)
{
    if (vic.fiq_depth) return vic.fiq_frames[vic.fiq_depth - 1].prio;
    return (vic.fiq_con & VIC_FIQ_CON_MASK_PRIORITY) >> VIC_FIQ_CON_MASK_PRIORITY_SHIFT;
}

static int find_pending(bool fiq)
{
    int best = -1;
    uint32_t bestp = 0, mask = fiq ? fiq_mask_prio() : irq_mask_prio();
    for (unsigned w = 0; w < ARRAY_SIZE(vic.lvl_bits); w++)
        for (uint32_t bits = vic.lvl_bits[w]; bits; bits &= bits - 1) {
            int i = (int)(w * 32 + __builtin_ctz(bits));
            if (vic.fiq[i] != fiq || vic.prio[i] <= mask || vic.hold[i]) continue;
            uint32_t p = ((uint32_t)vic.prio[i] << 16) | (VIC_NLINES - i);   /* emu: same prio -> lower line wins */
            if (p > bestp) { bestp = p; best = i; }
        }
    return best;
}

void irq_kick(void);

static void update(void)
{
    int old = vic.pending_irq;
    vic.pending_irq = find_pending(false);
    int f = find_pending(true);
    if (f >= 0 && f != vic.pending_fiq && log_once(0x5649430000000000ull | (unsigned)f))
        LOGW("vic", "FIQ line %d pending (prio %u): FIQ is not modelled (C §9)", f, vic.prio[f]);
    vic.pending_fiq = f;
    if (vic.pending_irq >= 0 && vic.pending_irq != old) irq_kick();
}

static void line_change(unsigned n, int level)
{
    if (n >= VIC_NLINES) return;
    set_level(n, level != 0);
    if (level && !vic.prio[n] && log_once(0x5649431000000000ull | n))
        LOGD("vic", "line %u raised while its priority is 0 (not registered yet)", n);
    update();
}

int vic_pending(void) { return vic.pending_irq; }
void vic_hold(unsigned n, bool hold)
{
    if (n >= VIC_NLINES || vic.hold[n] == hold) return;
    vic.hold[n] = hold;
    update();
}
bool vic_held(unsigned n) { return n < VIC_NLINES && vic.hold[n]; }
unsigned vic_priority(unsigned n) { return n < VIC_NLINES ? vic.prio[n] : 0; }
bool vic_is_fiq(unsigned n) { return n < VIC_NLINES && vic.fiq[n]; }
unsigned vic_depth(void) { return vic.irq_depth; }
uint64_t vic_taken_count(unsigned n) { return n < VIC_NLINES ? vic.taken[n] : 0; }

int vic_take(void)
{
    int n = vic.pending_irq;
    if (n < 0 || vic.irq_depth >= VIC_FRAME_DEPTH) return -1;
    vic.irq_frames[vic.irq_depth].irq = (uint8_t)n;
    vic.irq_frames[vic.irq_depth].prio = vic.prio[n];
    vic.irq_depth++;
    vic.taken[n]++;
    update();
    return n;
}

void vic_ack(void)
{
    if (vic.irq_depth) vic.irq_depth--;
    if (!vic.irq_depth) vic.irq_con &= ~VIC_IRQ_CON_MASK_PRIORITY;
    update();
}

static int fiq_take(void)
{
    int n = vic.pending_fiq;
    if (n < 0 || vic.fiq_depth >= VIC_FRAME_DEPTH) return -1;
    vic.fiq_frames[vic.fiq_depth].irq = (uint8_t)n;
    vic.fiq_frames[vic.fiq_depth].prio = vic.prio[n];
    vic.fiq_depth++;
    update();
    return n;
}

static uint32_t vic_read(void *o, uint32_t off, unsigned size)
{
    uint32_t v = 0;
    switch (off & ~3u) {
    case VIC_ID: v = 0x0031C000; break;
    case VIC_FIQ_CON:
        v = fiq_mask_prio() << VIC_FIQ_CON_MASK_PRIORITY_SHIFT;
        if (vic.pending_fiq >= 0) v |= (uint32_t)vic.prio[vic.pending_fiq] << VIC_FIQ_CON_PRIORITY_SHIFT | vic.pending_fiq;
        break;
    case VIC_IRQ_CON:
        v = irq_mask_prio() << VIC_IRQ_CON_MASK_PRIORITY_SHIFT;
        if (vic.pending_irq >= 0) v |= (uint32_t)vic.prio[vic.pending_irq] << VIC_IRQ_CON_PRIORITY_SHIFT | vic.pending_irq;
        break;
    case VIC_IRQ_CURRENT: {
        int n = vic_take();
        if (log_once(0x5649432000000000ull | bus_cur_pc))
            LOGW("vic", "guest reads VIC_IRQ_CURRENT at pc=%08x (-> %d): IRQ entry is done by the host", bus_cur_pc, n);
        v = n >= 0 ? (uint32_t)n : 0;
        break;
    }
    case VIC_FIQ_CURRENT: { int n = fiq_take(); v = n >= 0 ? (uint32_t)n : 0; break; }
    default:
        if (off >= VIC_CON0 && off < VIC_CON0 + 4 * VIC_NLINES) {
            unsigned n = (off - VIC_CON0) / 4;
            v = (uint32_t)vic.prio[n] << VIC_CON_PRIORITY_SHIFT | (vic.fiq[n] ? VIC_CON_FIQ : 0);
        } else if (log_once(0x5649433000000000ull | off)) LOGW("vic", "read unknown reg +%03x pc=%08x", off, bus_cur_pc);
    }
    return size == 4 ? v : (v >> ((off & 3) * 8)) & (size == 2 ? 0xFFFF : 0xFF);
}

static void vic_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    switch (off & ~3u) {
    case VIC_IRQ_ACK: vic_ack(); return;
    case VIC_FIQ_ACK:
        if (vic.fiq_depth) vic.fiq_depth--;
        if (!vic.fiq_depth) vic.fiq_con &= ~VIC_FIQ_CON_MASK_PRIORITY;
        break;
    case VIC_IRQ_CON: vic.irq_con = val & VIC_IRQ_CON_MASK_PRIORITY; break;
    case VIC_FIQ_CON: vic.fiq_con = val & VIC_FIQ_CON_MASK_PRIORITY; break;
    default:
        if (off >= VIC_CON0 && off < VIC_CON0 + 4 * VIC_NLINES) {
            unsigned n = (off - VIC_CON0) / 4;
            vic.fiq[n] = (val & VIC_CON_FIQ) != 0;
            vic.prio[n] = (uint8_t)((val & VIC_CON_PRIORITY) >> VIC_CON_PRIORITY_SHIFT);
            LOGD("vic", "CON%u <- %03x (prio %u%s) pc=%08x", n, val, vic.prio[n], vic.fiq[n] ? ", FIQ" : "", bus_cur_pc);
        } else if (log_once(0x5649434000000000ull | off)) LOGW("vic", "write unknown reg +%03x <- %08x pc=%08x", off, val, bus_cur_pc);
    }
    update();
}

static const mmio_ops_t vic_ops = { vic_read, vic_write };

static void vic_reset(void)
{
    memset(&vic, 0, sizeof vic);
    vic.pending_irq = vic.pending_fiq = -1;
    for (unsigned n = 0; n < VIC_NLINES && n < IRQ_LINES; n++) set_level(n, irq_level(n));
    update();
}

static int vic_init(void)
{
    vic_reset();
    irq_set_controller(line_change);
    return mmio_map(PMB8876_VIC_BASE, VIC_IO_SIZE, &vic_ops, NULL, "vic");
}

static void vic_fini(void)
{
    char buf[512];
    int k = 0;
    for (int n = 0; n < VIC_NLINES; n++)
        if (vic.taken[n] && k < (int)sizeof buf - 32) k += snprintf(buf + k, sizeof buf - k, " %d:%llu", n, (unsigned long long)vic.taken[n]);
    if (k) LOGI("vic", "IRQs taken (line:count):%s", buf);
}

EL71_DEVICE(vic, .init = vic_init, .reset = vic_reset, .fini = vic_fini, .prio = 5);
