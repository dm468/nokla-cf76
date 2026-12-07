/* dev/dmac.c — DMAC F3000000 (ARM PL080 as in PMB8876), M1-T8 (lcd.h).  Reduced port of pmb887x-emu dmac.c
 * (GPL-2.0): 8 channels, LLI chains, TC IRQ per channel (VIC 36+n, masked by CONFIG.ITC), error IRQ 35 (never set).
 * Data moves synchronously when a channel can run (enable, peripheral request via dmac_kick()); the channel then
 * stays "enabled" for a short simulated bus time and the TC (and the next LLI item) is applied by a host timer, so a
 * driver that enables a channel and only then marks the job busy never sees the TC interrupt first.
 * Flow control: 0 M2M, 1 M2P / 2 P2M (DMAC counts TransferSize), 5 M2P / 6 P2M with the peripheral as flow
 * controller (DIF TX: packet length = DIF TPS_CTRL).  Peripherals hook in with dmac_periph_register(); channels for
 * unhooked peripherals are logged once and left enabled (as if the request never came).
 * Guest addresses are physical = process addresses (identity), read directly when mapped, else via bus_read. */
#include <string.h>
#include "dev.h"
#include "lcd.h"
#include "irq.h"
#include "log.h"
#include "mem.h"
#include "decode.h"
#include "timers.h"
#include "pmb_mod.h"
#include "cpu_regs.h"
#include "sysregs.h"

typedef struct ch {
    uint32_t src, dst, lli, control, config;
    htimer_t *done_timer;     /* simulated end of the current item -> TC / next LLI */
    bool busy;                /* data moved, completion pending */
    bool finish_pending;      /* completion will end the item (else: just becomes runnable again) */
    uint64_t bytes;
} ch_t;

static struct {
    uint32_t config, sync, tc_raw, err_raw;
    ch_t ch[DMAC_NCH];
    const dmac_periph_t *periph[16];
    const dmac_periph_t *periph1[16];   /* same request line with SCU_DMARS bit[line] = 1 (MCI on 6 and 13) */
    bool in_run;
    int line_state[DMAC_NCH];
} m;

static dmac_stats_t st;
const dmac_stats_t *dmac_get_stats(void) { return &st; }

void dmac_periph_register(unsigned req, const dmac_periph_t *p)
{
    if (req < 16) m.periph[req] = p;
}
void dmac_periph_register_sel(unsigned req, unsigned sel, const dmac_periph_t *p)
{
    if (req < 16) (sel ? m.periph1 : m.periph)[req] = p;
}
/* request line -> peripheral: SCU_DMARS bit[line] selects between the two sources when both are hooked */
static const dmac_periph_t *periph_on(unsigned line)
{
    const dmac_periph_t *p0 = m.periph[line], *p1 = m.periph1[line];
    if (!p1) return p0;
    if (!p0) return p1;
    return (scu_get_dmars() >> line) & 1 ? p1 : p0;
}

static void update_irq(void)
{
    for (int i = 0; i < DMAC_NCH; i++) {
        int lvl = (m.tc_raw >> i) & 1 && (m.ch[i].config & DMAC_CH_CONFIG_INT_MASK_TC);
        if (lvl != m.line_state[i]) {
            m.line_state[i] = lvl;
            irq_set(DMAC_IRQ_CH0 + i, lvl);
        }
    }
}

static unsigned width(uint32_t control, int dst)
{
    unsigned w = dst ? (control & DMAC_CH_CONTROL_D_WIDTH) >> DMAC_CH_CONTROL_D_WIDTH_SHIFT
                     : (control & DMAC_CH_CONTROL_S_WIDTH) >> DMAC_CH_CONTROL_S_WIDTH_SHIFT;
    return w > 2 ? 4 : 1u << w;
}

static uint32_t mem_rd(uint32_t a, unsigned w)
{
    uint32_t v = 0;
    if (mem_readable(a, w)) memcpy(&v, (const void *)(uintptr_t)a, w);
    else if (!bus_read(a, w, &v) && log_once(0x444D410000000000ull | a)) LOGW("dmac", "read from wild address %08x", a);
    return v;
}
static void mem_wr(uint32_t a, uint32_t v, unsigned w)
{
    if (mem_writable(a, w)) memcpy((void *)(uintptr_t)a, &v, w);
    else if (!bus_write(a, w, v) && log_once(0x444D410100000000ull | a)) LOGW("dmac", "write to wild address %08x", a);
}

/* source stream: items of src width, assembled/split to dst width (little endian) */
static uint32_t src_item(ch_t *c, unsigned dw)
{
    unsigned sw = width(c->control, 0);
    uint32_t v = 0;
    for (unsigned got = 0; got < dw; got += sw) {
        uint32_t x = mem_rd(c->src, sw < dw ? sw : dw);
        v |= x << (got * 8);
        if (c->control & DMAC_CH_CONTROL_SI) c->src += sw < dw ? sw : dw;
        if (sw >= dw) break;
    }
    return v;
}

static void complete_later(ch_t *c, uint32_t bytes, bool finish)
{
    c->busy = true;
    c->finish_pending = finish;
    c->bytes += bytes;
    st.bytes += bytes;
    htimer_mod_in(c->done_timer, 20000ull + 20ull * bytes);   /* ~50 MB/s */
}

static void finish_item(ch_t *c, int n)
{
    uint32_t lli = c->lli & ~3u;
    if (c->control & DMAC_CH_CONTROL_I) { m.tc_raw |= 1u << n; st.tc_irqs++; }
    if (lli) {
        c->src = mem_rd(lli, 4);
        c->dst = mem_rd(lli + 4, 4);
        c->lli = mem_rd(lli + 8, 4);
        c->control = mem_rd(lli + 12, 4);
        st.lli_loads++;
        LOGT("dmac", "ch%d LLI %08x: %08x -> %08x lli %08x ctl %08x", n, lli, c->src, c->dst, c->lli, c->control);
    } else {
        c->config &= ~DMAC_CH_CONFIG_ENABLE;
        LOGT("dmac", "ch%d done (%llu bytes)", n, (unsigned long long)c->bytes);
        c->bytes = 0;
    }
    update_irq();
}

static void run_channel(int n)
{
    ch_t *c = &m.ch[n];
    if (!(c->config & DMAC_CH_CONFIG_ENABLE) || !(m.config & DMAC_CONFIG_ENABLE) || (c->config & DMAC_CH_CONFIG_HALT) ||
        c->busy)
        return;
    uint32_t flow = c->config & DMAC_CH_CONFIG_FLOW_CTRL;
    unsigned sper = (c->config & DMAC_CH_CONFIG_SRC_PERIPH) >> DMAC_CH_CONFIG_SRC_PERIPH_SHIFT;
    unsigned dper = (c->config & DMAC_CH_CONFIG_DST_PERIPH) >> DMAC_CH_CONFIG_DST_PERIPH_SHIFT;
    uint32_t size = c->control & DMAC_CH_CONTROL_TRANSFER_SIZE;
    unsigned sw = width(c->control, 0), dw = width(c->control, 1);
    const dmac_periph_t *dp = periph_on(dper), *sp = periph_on(sper);
    st.runs++;

    switch (flow) {
    case DMAC_CH_CONFIG_FLOW_CTRL_MEM2MEM: {
        if (!size) return;
        uint32_t bytes = size * sw;
        for (uint32_t i = 0; i < bytes / dw; i++) {
            uint32_t v = src_item(c, dw);
            mem_wr(c->dst, v, dw);
            if (c->control & DMAC_CH_CONTROL_DI) c->dst += dw;
        }
        c->control &= ~DMAC_CH_CONTROL_TRANSFER_SIZE;
        st.items += bytes / dw;
        LOGT("dmac", "ch%d M2M %u bytes", n, bytes);
        complete_later(c, bytes, true);
        return;
    }
    case DMAC_CH_CONFIG_FLOW_CTRL_MEM2PER:
    case DMAC_CH_CONFIG_FLOW_CTRL_MEM2PER_PER: {
        if (!dp || !dp->tx_push) break;
        bool per_fc = flow == DMAC_CH_CONFIG_FLOW_CTRL_MEM2PER_PER;
        uint32_t want = per_fc ? dp->tx_want(dp->opaque) : size * sw / dw;
        if (!want) return;
        if ((c->control & DMAC_CH_CONTROL_SI) && sw == dw && mem_readable(c->src, want * dw)) {
            /* plain RAM source (LCD frames, ~25 x 150 KB/s in Java): no per-item region lookup, bulk push */
            const uint8_t *s = (const uint8_t *)(uintptr_t)c->src;
            if (dp->tx_push_n) dp->tx_push_n(dp->opaque, s, want, dw);
            else
                for (uint32_t i = 0; i < want; i++, s += dw) {
                    uint32_t v = 0;
                    memcpy(&v, s, dw);
                    dp->tx_push(dp->opaque, v, dw);
                }
            c->src += want * dw;
            if (c->control & DMAC_CH_CONTROL_DI) c->dst += want * dw;
        } else
        for (uint32_t i = 0; i < want; i++) {
            uint32_t v = src_item(c, dw);
            dp->tx_push(dp->opaque, v, dw);
            if (c->control & DMAC_CH_CONTROL_DI) c->dst += dw;
        }
        st.items += want;
        bool last = per_fc ? dp->tx_last(dp->opaque) : true;
        if (!per_fc) c->control &= ~DMAC_CH_CONTROL_TRANSFER_SIZE;
        LOGT("dmac", "ch%d M2P %s: %u x %u bytes%s", n, dp->name, want, dw, last ? " (last)" : "");
        complete_later(c, want * dw, last);
        return;
    }
    case DMAC_CH_CONFIG_FLOW_CTRL_PER2MEM:
    case DMAC_CH_CONFIG_FLOW_CTRL_PER2MEM_PER: {
        if (!sp || !sp->rx_pop) break;
        bool per_fc = flow == DMAC_CH_CONFIG_FLOW_CTRL_PER2MEM_PER;
        uint32_t avail = sp->rx_avail(sp->opaque);
        uint32_t cnt = per_fc ? avail : (avail < size ? avail : size);
        if (!cnt) return;
        for (uint32_t i = 0; i < cnt; i++) {
            uint32_t v = sp->rx_pop(sp->opaque, sw);
            mem_wr(c->dst, v, sw);
            if (c->control & DMAC_CH_CONTROL_DI) c->dst += sw;
        }
        st.items += cnt;
        bool last = true;
        if (!per_fc) {
            size -= cnt;
            c->control = (c->control & ~DMAC_CH_CONTROL_TRANSFER_SIZE) | size;
            last = size == 0;
        }
        LOGT("dmac", "ch%d P2M %s: %u x %u bytes", n, sp->name, cnt, sw);
        complete_later(c, cnt * sw, last);
        return;
    }
    default:
        break;
    }
    st.unhandled++;
    if (log_once(0x444D410200000000ull | (uint64_t)n << 16 | c->config))
        LOGW("dmac", "ch%d: flow %u src periph %u dst periph %u not serviced (config %08x control %08x %08x->%08x)", n,
             flow >> DMAC_CH_CONFIG_FLOW_CTRL_SHIFT, sper, dper, c->config, c->control, c->src, c->dst);
}

static void run_all(void)
{
    if (m.in_run) return;
    m.in_run = true;
    for (int i = 0; i < DMAC_NCH; i++) run_channel(i);
    m.in_run = false;
}

void dmac_kick(void) { run_all(); }

static void on_done(void *opaque)
{
    ch_t *c = opaque;
    int n = (int)(c - m.ch);
    c->busy = false;
    if (c->finish_pending) finish_item(c, n);
    run_all();
}

static uint32_t dmac_read(void *o, uint32_t off, unsigned size)
{
    uint32_t v = 0, a = off & ~3u;
    if (a >= 0x100 && a < 0x200) {
        ch_t *c = &m.ch[(a - 0x100) / 0x20];
        switch (a & 0x1F) {
        case 0x00: v = c->src; break;
        case 0x04: v = c->dst; break;
        case 0x08: v = c->lli; break;
        case 0x0C: v = c->control; break;
        case 0x10: v = c->config | ((c->config & DMAC_CH_CONFIG_ENABLE) && c->busy ? DMAC_CH_CONFIG_ACTIVE : 0); break;
        default: break;
        }
        return pmod_rd_sub(v, off, size);
    }
    uint32_t tc_mask = 0;
    for (int i = 0; i < DMAC_NCH; i++)
        if (m.ch[i].config & DMAC_CH_CONFIG_INT_MASK_TC) tc_mask |= 1u << i;
    switch (a) {
    case DMAC_INT_STATUS: v = m.tc_raw & tc_mask; break;
    case DMAC_TC_STATUS: v = m.tc_raw & tc_mask; break;
    case DMAC_ERR_STATUS: v = 0; break;
    case DMAC_RAW_TC_STATUS: v = m.tc_raw; break;
    case DMAC_RAW_ERR_STATUS: v = m.err_raw; break;
    case DMAC_EN_CHAN:
        for (int i = 0; i < DMAC_NCH; i++)
            if (m.ch[i].config & DMAC_CH_CONFIG_ENABLE) v |= 1u << i;
        break;
    case DMAC_CONFIG: v = m.config; break;
    case DMAC_SYNC: v = m.sync; break;
    case DMAC_PERIPH_ID0: case DMAC_PERIPH_ID1: case DMAC_PERIPH_ID2: case DMAC_PERIPH_ID3:
        v = (0x00041080u >> ((a - DMAC_PERIPH_ID0) * 2)) & 0xFF; break;
    case DMAC_PCELL_ID0: case DMAC_PCELL_ID1: case DMAC_PCELL_ID2: case DMAC_PCELL_ID3:
        v = (0xB105F00Du >> ((a - DMAC_PCELL_ID0) * 2)) & 0xFF; break;
    case DMAC_TC_CLEAR: case DMAC_ERR_CLEAR: case DMAC_SOFT_BREQ: case DMAC_SOFT_SREQ: case DMAC_SOFT_LBREQ:
    case DMAC_SOFT_LSREQ: v = 0; break;
    default:
        if (log_once(0x444D410300000000ull | a)) LOGW("dmac", "read unknown +%03x pc=%08x", a, bus_cur_pc);
    }
    return pmod_rd_sub(v, off, size);
}

static void dmac_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (a >= 0x100 && a < 0x200) {
        int n = (int)(a - 0x100) / 0x20;
        ch_t *c = &m.ch[n];
        uint32_t *r = NULL;
        switch (a & 0x1F) {
        case 0x00: r = &c->src; break;
        case 0x04: r = &c->dst; break;
        case 0x08: r = &c->lli; break;
        case 0x0C: r = &c->control; break;
        case 0x10: r = &c->config; break;
        default: return;
        }
        uint32_t old = *r;
        *r = pmod_wr_sub(*r, off, val, size);
        LOGT("dmac", "ch%d W +%02x <- %08x pc=%08x", n, a & 0x1F, *r, bus_cur_pc);
        if ((a & 0x1F) == 0x10) {
            c->config &= ~DMAC_CH_CONFIG_ACTIVE;
            if ((old & DMAC_CH_CONFIG_ENABLE) && !(c->config & DMAC_CH_CONFIG_ENABLE) && c->busy) {
                /* disabled while "in flight": drop the pending completion (data already moved) */
                htimer_stop(c->done_timer);
                c->busy = false;
            }
            update_irq();
            run_all();
        }
        return;
    }
    LOGT("dmac", "W +%03x <- %08x pc=%08x", a, val, bus_cur_pc);
    switch (a) {
    case DMAC_CONFIG: m.config = val; run_all(); break;
    case DMAC_SYNC: m.sync = val; break;
    case DMAC_TC_CLEAR: m.tc_raw &= ~val; update_irq(); break;
    case DMAC_ERR_CLEAR: m.err_raw &= ~val; break;
    case DMAC_SOFT_BREQ: case DMAC_SOFT_SREQ: case DMAC_SOFT_LBREQ: case DMAC_SOFT_LSREQ:
        if (val && log_once(0x444D410400000000ull | a)) LOGW("dmac", "software request +%02x <- %08x not modelled", a, val);
        break;
    default:
        if (log_once(0x444D410500000000ull | a)) LOGW("dmac", "write unknown +%03x <- %08x pc=%08x", a, val, bus_cur_pc);
    }
}

static const mmio_ops_t dmac_ops = { dmac_read, dmac_write };

static void dmac_reset(void)
{
    for (int i = 0; i < DMAC_NCH; i++) {
        ch_t *c = &m.ch[i];
        if (c->done_timer) htimer_stop(c->done_timer);
        htimer_t *t = c->done_timer;
        memset(c, 0, sizeof *c);
        c->done_timer = t;
    }
    m.config = m.sync = m.tc_raw = m.err_raw = 0;
    update_irq();
}

static int dmac_init(void)
{
    for (int i = 0; i < DMAC_NCH; i++) {
        static const char *names[DMAC_NCH] = { "dmac0", "dmac1", "dmac2", "dmac3", "dmac4", "dmac5", "dmac6", "dmac7" };
        m.ch[i].done_timer = htimer_new(names[i], on_done, &m.ch[i]);
        m.line_state[i] = 0;
    }
    return mmio_map(DMAC_BASE_ADDR, 0x1000, &dmac_ops, NULL, "dmac");
}

static void dmac_fini(void)
{
    LOGI("dmac", "%llu runs, %llu items, %llu bytes, %llu TC, %llu LLI, %llu unserviced",
         (unsigned long long)st.runs, (unsigned long long)st.items, (unsigned long long)st.bytes,
         (unsigned long long)st.tc_irqs, (unsigned long long)st.lli_loads, (unsigned long long)st.unhandled);
}

EL71_DEVICE(dmac, .init = dmac_init, .reset = dmac_reset, .fini = dmac_fini, .prio = 55);
