/* dev/i2c.c — I2C v2 master F7600000 (IRQ 155 single req, 156 burst req, 157 error, 158 protocol).  M1-T6a.
 * Port of pmb887x-emu i2c_v2.c (GPL-2.0).  Difference: the emu advances the bus one step per byte time on a
 * QEMU timer; here the bus is infinitely fast — every register access runs the state machine until it waits for
 * the firmware (FIFO fill/drain, ICR ack, END/RESTART control).  So a driver that polls status sees progress on the
 * next read and an IRQ-driven driver gets its request lines raised during its own register write.
 * Slaves attach with i2c_attach() (sysregs.h); unknown addresses NACK.  DMA mode (DMAE) is not modelled (journal). */
#include <string.h>
#include "dev.h"
#include "decode.h"
#include "log.h"
#include "pmb_mod.h"
#include "sysregs.h"

#define FIFO_SIZE 8
#define FIFO_ICR_MASK (I2Cv2_ICR_BREQ_INT | I2Cv2_ICR_LBREQ_INT | I2Cv2_ICR_SREQ_INT | I2Cv2_ICR_LSREQ_INT)
#define MIN(a, b) ((a) < (b) ? (a) : (b))
enum { ST_NONE, ST_TX, ST_RX, ST_RESTART };
enum { OUT_SINGLE, OUT_BURST, OUT_ERROR, OUT_PROTO };

/* ---- bus ---- */
static struct { const i2c_slave_ops_t *ops; void *opaque; const char *name; } slaves[128];
static int cur_slave = -1;

int i2c_attach(uint8_t addr, const i2c_slave_ops_t *ops, void *opaque, const char *name)
{
    if (addr >= 128 || slaves[addr].ops) { LOGE("i2c", "cannot attach %s at %02x", name, addr); return -1; }
    slaves[addr].ops = ops;
    slaves[addr].opaque = opaque;
    slaves[addr].name = name;
    return 0;
}
static int bus_start(uint8_t addr, bool rd)
{
    if (cur_slave >= 0 && cur_slave != addr && slaves[cur_slave].ops->stop) slaves[cur_slave].ops->stop(slaves[cur_slave].opaque);
    cur_slave = -1;
    if (!slaves[addr].ops) {
        if (log_once(0x12C0000000ull | addr)) LOGW("i2c", "no slave at %02x (NACK) pc=%08x", addr, bus_cur_pc);
        return -1;
    }
    if (slaves[addr].ops->start && slaves[addr].ops->start(slaves[addr].opaque, rd)) return -1;
    cur_slave = addr;
    return 0;
}
static int bus_send(uint8_t b)
{
    if (cur_slave < 0) return -1;
    return slaves[cur_slave].ops->send ? slaves[cur_slave].ops->send(slaves[cur_slave].opaque, b) : 0;
}
static uint8_t bus_recv(void)
{
    if (cur_slave < 0) return 0xFF;
    return slaves[cur_slave].ops->recv ? slaves[cur_slave].ops->recv(slaves[cur_slave].opaque) : 0xFF;
}
static void bus_end(void)
{
    if (cur_slave >= 0 && slaves[cur_slave].ops->stop) slaves[cur_slave].ops->stop(slaves[cur_slave].opaque);
    cur_slave = -1;
}
static void bus_nack(void) { /* slaves here do not care about the master NACK */ }

/* ---- controller ---- */
static const int i2c_lines[4] = { PMB8876_I2C_SINGLE_REQ_IRQ, PMB8876_I2C_BURST_REQ_IRQ, PMB8876_I2C_ERROR_IRQ,
                                  PMB8876_I2C_PROTOCOL_IRQ };
static struct {
    pmod_clc_t clc;
    pmod_srb_t srb;
    pmod_srb_ext_t proto, err;
    int state;
    uint32_t fifo[FIFO_SIZE];
    unsigned f_rd, f_cnt;
    bool pending, addr_sent, end, restart, fifo_req, is_read;
    uint8_t addr;
    uint32_t rx_total, rx_in_fifo, tx_rem, rx_rem;
    uint32_t runctrl, fdivcfg, fdivhighcfg, addrcfg, mrpsctrl, fifocfg, tpsctrl, timcfg, dmae, rpsstat;
    uint64_t transfers;
} c;

static void f_reset(void) { c.f_rd = c.f_cnt = 0; }
static bool f_full(void) { return c.f_cnt >= FIFO_SIZE; }
static unsigned f_free(void) { return FIFO_SIZE - c.f_cnt; }
static void f_push(uint32_t v) { if (!f_full()) { c.fifo[(c.f_rd + c.f_cnt) % FIFO_SIZE] = v; c.f_cnt++; } }
static uint32_t f_pop(void) { if (!c.f_cnt) return 0; uint32_t v = c.fifo[c.f_rd]; c.f_rd = (c.f_rd + 1) % FIFO_SIZE; c.f_cnt--; return v; }

static bool running(void) { return pmod_clc_enabled(&c.clc) && c.runctrl; }
static void schedule(void) { c.pending = true; }

static int router(void *o, int ev)
{
    switch (1u << ev) {
    case I2Cv2_ISR_LSREQ_INT: case I2Cv2_ISR_SREQ_INT: case I2Cv2_ISR_LBREQ_INT: return OUT_SINGLE;
    case I2Cv2_ISR_BREQ_INT: return OUT_BURST;
    case I2Cv2_ISR_I2C_P_INT: return OUT_PROTO;
    case I2Cv2_ISR_I2C_ERR_INT: return OUT_ERROR;
    }
    return -1;
}

static uint32_t rx_align(void) { return 1u << ((c.fifocfg & I2Cv2_FIFOCFG_RXFA) >> I2Cv2_FIFOCFG_RXFA_SHIFT); }
static uint32_t tx_align(void) { return 1u << ((c.fifocfg & I2Cv2_FIFOCFG_TXFA) >> I2Cv2_FIFOCFG_TXFA_SHIFT); }
static uint32_t rx_burst(void) { return (1u << ((c.fifocfg & I2Cv2_FIFOCFG_RXBS) >> I2Cv2_FIFOCFG_RXBS_SHIFT)) * (4 / rx_align()); }
static uint32_t tx_burst(void) { return (1u << ((c.fifocfg & I2Cv2_FIFOCFG_TXBS) >> I2Cv2_FIFOCFG_TXBS_SHIFT)) * (4 / tx_align()); }

static void fifo_req(void)
{
    if (c.fifo_req) return;
    if (c.state == ST_TX) {
        uint32_t bsz = tx_burst(), ssz = 4 / tx_align(), bcnt = bsz / ssz;
        uint32_t rem = c.tx_rem - MIN(c.tx_rem, c.f_cnt * ssz);
        if (!rem) return;
        if (rem >= bsz && f_free() < bcnt) return;
        if (rem < bsz && f_free() < 1) return;
        if (c.fifocfg & I2Cv2_FIFOCFG_TXFC) {
            if (rem > bsz) pmod_srb_set_isr(&c.srb, I2Cv2_ISR_BREQ_INT);
            else if (rem == bsz) pmod_srb_set_isr(&c.srb, I2Cv2_ISR_LBREQ_INT);
            else if (rem > ssz) pmod_srb_set_isr(&c.srb, I2Cv2_ISR_SREQ_INT);
            else pmod_srb_set_isr(&c.srb, I2Cv2_ISR_LSREQ_INT);
            c.fifo_req = true;
        } else if (f_free() >= bsz) {
            pmod_srb_set_isr(&c.srb, I2Cv2_ISR_BREQ_INT);
            c.fifo_req = true;
        }
    } else if (c.state == ST_RX) {
        uint32_t bsz = rx_burst(), ssz = 4 / rx_align();
        uint32_t pend = c.rx_rem + c.rx_in_fifo;
        uint32_t preq = (pend + ssz - 1) / ssz, bcnt = bsz / ssz;
        if (!c.rx_in_fifo) return;
        if (c.fifocfg & I2Cv2_FIFOCFG_RXFC) {
            if (pend > bsz) pmod_srb_set_isr(&c.srb, I2Cv2_ISR_BREQ_INT);
            else if (preq == bcnt) pmod_srb_set_isr(&c.srb, I2Cv2_ISR_LBREQ_INT);
            else if (pend > ssz) pmod_srb_set_isr(&c.srb, I2Cv2_ISR_SREQ_INT);
            else pmod_srb_set_isr(&c.srb, I2Cv2_ISR_LSREQ_INT);
        } else {
            if (c.rx_in_fifo >= bsz) pmod_srb_set_isr(&c.srb, I2Cv2_ISR_BREQ_INT);
            else pmod_srb_set_isr(&c.srb, I2Cv2_ISR_SREQ_INT);
        }
        c.fifo_req = true;
    }
}

static void kernel_reset(int st)
{
    c.state = st;
    c.addr_sent = false;
    c.tx_rem = c.rx_rem = c.rx_total = c.rx_in_fifo = 0;
    c.end = c.restart = false;
    c.fifo_req = false;
}

static void transfer_error(void)
{
    c.mrpsctrl = 0;
    pmod_srb_ext_set_isr(&c.proto, I2Cv2_PIRQSS_TX_END);
    pmod_srb_ext_set_icr(&c.proto, I2Cv2_PIRQSS_RX);
    bus_end();
    f_reset();
    kernel_reset(ST_NONE);
    schedule();
}

static void transfer_done(void)
{
    c.rpsstat = c.rx_total;
    c.mrpsctrl = 0;
    c.transfers++;
    pmod_srb_ext_set_isr(&c.proto, I2Cv2_PIRQSS_TX_END);
    pmod_srb_ext_set_icr(&c.proto, I2Cv2_PIRQSS_RX);
    if (c.end) { bus_end(); kernel_reset(ST_NONE); }
    else if (c.restart) kernel_reset(ST_RESTART);
    else if (c.addrcfg & I2Cv2_ADDRCFG_SOPE) { bus_end(); kernel_reset(ST_NONE); }
    else kernel_reset(ST_RESTART);
    schedule();
}

static bool tx_from_fifo(void)
{
    uint32_t al = tx_align();
    while (c.f_cnt) {
        uint32_t v = f_pop();
        uint32_t n = MIN(4, c.tx_rem);
        if (!n) n = 4;      /* real hardware consumes a full FIFO word */
        for (uint32_t i = 0; i < n; i += al) {
            uint8_t b = (v >> (8 * i)) & 0xFF;
            if (c.tx_rem) c.tx_rem--;
            if (!c.addr_sent) {
                c.addr_sent = true;
                c.addr = b >> 1;
                c.is_read = b & 1;
                LOGT("i2c", "START %02x %s", c.addr, c.is_read ? "read" : "write");
                if (bus_start(c.addr, c.is_read)) return false;
            } else {
                LOGT("i2c", "TX %02x", b);
                if (bus_send(b)) return false;
            }
            if (c.end) { bus_nack(); return true; }
            if (c.restart) return true;
        }
    }
    return true;
}

static void rx_to_fifo(void)
{
    uint32_t al = rx_align();
    uint32_t rem = MIN(c.rx_rem, rx_burst()), got = 0;
    while (got < rem && !f_full()) {
        uint32_t v = 0, n = MIN(4, rem - got);
        for (uint32_t i = 0; i < n; i += al) {
            uint8_t b = bus_recv();
            LOGT("i2c", "RX %02x", b);
            v |= (uint32_t)b << (8 * i);
            got++;
            if (c.end) break;
        }
        f_push(v);
        if (c.end) break;
    }
    c.rx_rem -= got;
    c.rx_total += got;
    c.rx_in_fifo += got;
    if (got && !(c.fifocfg & I2Cv2_FIFOCFG_RXFC)) pmod_srb_ext_set_isr(&c.err, I2Cv2_ERRIRQSS_RXF_OFL);
}

static void start_tx(void)
{
    if (!running()) return;
    if (c.state == ST_RX && !c.rx_rem && !c.f_cnt) transfer_done();
    if (c.state != ST_RESTART && c.state != ST_NONE) return;
    if (c.tpsctrl) {
        kernel_reset(ST_TX);
        c.tx_rem = c.tpsctrl;
        fifo_req();
        c.tpsctrl = 0;
        schedule();
    }
}

static void work(void)
{
    if (!running()) return;
    switch (c.state) {
    case ST_NONE:
        if (c.tpsctrl) start_tx();
        break;
    case ST_TX:
        if (!tx_from_fifo()) {
            LOGT("i2c", "NACK");
            if (c.addrcfg & I2Cv2_ADDRCFG_SONA) f_reset();
            pmod_srb_ext_set_isr(&c.proto, I2Cv2_PIRQSS_NACK);
            transfer_done();
            return;
        }
        if (c.restart) { f_reset(); transfer_done(); return; }
        if (c.end) { transfer_done(); return; }
        fifo_req();
        if (!c.tx_rem) {
            if (c.mrpsctrl) {
                c.rx_rem = c.mrpsctrl;
                c.state = ST_RX;
                pmod_srb_ext_set_isr(&c.proto, I2Cv2_PIRQSS_RX);
                c.fifo_req = false;
            } else transfer_done();
            schedule();
        }
        break;
    case ST_RX:
        if (c.restart) { bus_nack(); transfer_done(); return; }
        rx_to_fifo();
        if (c.end) { bus_nack(); transfer_done(); return; }
        fifo_req();
        if (!c.rx_rem) {
            c.rpsstat = c.rx_total;
            c.mrpsctrl = 0;
            if (!c.f_cnt) transfer_done();
            else pmod_srb_ext_set_isr(&c.proto, I2Cv2_PIRQSS_TX_END);
        }
        break;
    case ST_RESTART:
        if (c.end) transfer_done();
        else if (c.tpsctrl) start_tx();
        break;
    }
}

/* run the bus until it waits for the firmware */
static void run_bus(void)
{
    for (int i = 0; i < 64 && c.pending; i++) { c.pending = false; work(); }
}

static void on_event(void *o, int ev, int level)
{
    uint32_t m = 1u << ev;
    if (!level && (m & FIFO_ICR_MASK) && (c.state == ST_RX || c.state == ST_TX)) { c.fifo_req = false; schedule(); }
}

static uint32_t i2c_read(void *o, uint32_t off, unsigned size)
{
    uint32_t v = 0;
    run_bus();
    if (off >= I2Cv2_RXD && off < I2Cv2_RXD + 0x4000) {
        if (!c.f_cnt) {
            pmod_srb_ext_set_isr(&c.err, I2Cv2_ERRIRQSS_RXF_UFL);
            transfer_error();
        } else {
            v = f_pop();
            c.rx_in_fifo -= MIN(c.rx_in_fifo, 4 / rx_align());
            if (!c.rx_in_fifo) schedule();
        }
        run_bus();
        return v;
    }
    if (off >= I2Cv2_TXD && off < I2Cv2_TXD + 0x4000) return 0;
    switch (off & ~3u) {
    case I2Cv2_CLC: v = pmod_clc_get(&c.clc); break;
    case I2Cv2_ID: v = 0xF057C012; break;
    case I2Cv2_RUNCTRL: v = c.runctrl; break;
    case I2Cv2_FDIVCFG: v = c.fdivcfg; break;
    case I2Cv2_FDIVHIGHCFG: v = c.fdivhighcfg; break;
    case I2Cv2_ADDRCFG: v = c.addrcfg; break;
    case I2Cv2_BUSSTAT:
        v = c.state != ST_NONE ? I2Cv2_BUSSTAT_BS_BUSY_MASTER : I2Cv2_BUSSTAT_BS_FREE;
        if (c.state == ST_RX) v |= I2Cv2_BUSSTAT_RnW;
        break;
    case I2Cv2_FIFOCFG: v = c.fifocfg; break;
    case I2Cv2_RPSSTAT: v = c.rpsstat; break;
    case I2Cv2_FFSSTAT: v = c.f_cnt; break;
    case I2Cv2_TIMCFG: v = c.timcfg; break;
    case I2Cv2_IMSC: v = pmod_srb_imsc(&c.srb); break;
    case I2Cv2_RIS: v = pmod_srb_ris(&c.srb); break;
    case I2Cv2_MIS: v = pmod_srb_mis(&c.srb); break;
    case I2Cv2_PIRQSS: v = c.proto.ris; break;
    case I2Cv2_PIRQSM: v = c.proto.imsc; break;
    case I2Cv2_ERRIRQSS: v = pmod_srb_ext_mis(&c.err); break;
    case I2Cv2_ERRIRQSM: v = c.err.imsc; break;
    case I2Cv2_DMAE: v = c.dmae; break;
    case I2Cv2_ENDDCTRL: case I2Cv2_MRPSCTRL: case I2Cv2_TPSCTRL: case I2Cv2_ICR: case I2Cv2_ISR:
    case I2Cv2_PIRQSC: case I2Cv2_ERRIRQSC: v = 0; break;
    default:
        if (log_once(((uint64_t)bus_cur_pc << 32) | (PMB8876_I2C_BASE + off)))
            LOGW("i2c", "unmodelled R %08x pc=%08x", PMB8876_I2C_BASE + off, bus_cur_pc);
    }
    return pmod_rd_sub(v, off, size);
}

static void i2c_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    run_bus();
    if (off >= I2Cv2_TXD && off < I2Cv2_TXD + 0x4000) {
        if (f_full()) {
            pmod_srb_ext_set_isr(&c.err, I2Cv2_ERRIRQSS_TXF_OFL);
            transfer_error();
        } else { f_push(val); schedule(); }
        run_bus();
        return;
    }
    switch (off & ~3u) {
    case I2Cv2_CLC: pmod_clc_set(&c.clc, val); schedule(); break;
    case I2Cv2_RUNCTRL:
        c.runctrl = val;
        if (!c.runctrl && c.state != ST_NONE) { bus_end(); kernel_reset(ST_NONE); f_reset(); }
        schedule();
        break;
    case I2Cv2_ENDDCTRL:
        if (c.state == ST_TX || c.state == ST_RX) {
            if (val & I2Cv2_ENDDCTRL_SETEND) c.end = true;
            if (val & I2Cv2_ENDDCTRL_SETRSC) c.restart = true;
        } else if (c.state == ST_RESTART && (val & I2Cv2_ENDDCTRL_SETEND)) c.end = true;
        schedule();
        break;
    case I2Cv2_FDIVCFG: c.fdivcfg = val; break;
    case I2Cv2_FDIVHIGHCFG: c.fdivhighcfg = val; break;
    case I2Cv2_ADDRCFG: c.addrcfg = val; break;
    case I2Cv2_MRPSCTRL: c.rx_total = 0; c.mrpsctrl = val; break;
    case I2Cv2_FIFOCFG: c.fifocfg = val; break;
    case I2Cv2_TPSCTRL: c.tpsctrl = val; start_tx(); break;
    case I2Cv2_TIMCFG: c.timcfg = val; break;
    case I2Cv2_IMSC: pmod_srb_set_imsc(&c.srb, val); break;
    case I2Cv2_ICR: pmod_srb_set_icr(&c.srb, val & ~(I2Cv2_ICR_I2C_ERR_INT | I2Cv2_ICR_I2C_P_INT)); break;
    case I2Cv2_ISR: pmod_srb_set_isr(&c.srb, val); break;
    case I2Cv2_PIRQSM: pmod_srb_ext_set_imsc(&c.proto, val); break;
    case I2Cv2_PIRQSC: pmod_srb_ext_set_icr(&c.proto, val); break;
    case I2Cv2_ERRIRQSM: pmod_srb_ext_set_imsc(&c.err, val); break;
    case I2Cv2_ERRIRQSC: pmod_srb_ext_set_icr(&c.err, val); break;
    case I2Cv2_DMAE:
        c.dmae = val;
        c.srb.dmae = val;
        if (val && log_once(0x12CD0000000ull)) LOGW("i2c", "DMAE <- %08x: I2C DMA mode is not modelled pc=%08x", val, bus_cur_pc);
        break;
    default:
        if (log_once(((uint64_t)bus_cur_pc << 32) | (PMB8876_I2C_BASE + off) | 1))
            LOGW("i2c", "unmodelled W %08x <- %08x pc=%08x", PMB8876_I2C_BASE + off, val, bus_cur_pc);
    }
    run_bus();
}
static const mmio_ops_t i2c_ops = { i2c_read, i2c_write };

static void i2c_reset(void)
{
    if (c.state != ST_NONE) bus_end();
    memset(&c, 0, sizeof c);
    pmod_clc_init(&c.clc);
    pmod_clc_set(&c.clc, MOD_CLC_DISR);
    pmod_srb_init(&c.srb, i2c_lines, 4);
    c.srb.router = router;
    c.srb.on_event = on_event;
    pmod_srb_ext_init(&c.err, &c.srb, I2Cv2_ISR_I2C_ERR_INT);
    pmod_srb_ext_init(&c.proto, &c.srb, I2Cv2_ISR_I2C_P_INT);
    pmod_srb_ext_set_imsc(&c.proto, I2Cv2_PIRQSM_AM | I2Cv2_PIRQSM_GC | I2Cv2_PIRQSM_MC | I2Cv2_PIRQSM_AL |
                                        I2Cv2_PIRQSM_NACK | I2Cv2_PIRQSM_TX_END | I2Cv2_PIRQSM_RX);
    pmod_srb_ext_set_imsc(&c.err, I2Cv2_ERRIRQSM_RXF_UFL | I2Cv2_ERRIRQSM_RXF_OFL | I2Cv2_ERRIRQSM_TXF_UFL |
                                      I2Cv2_ERRIRQSM_TXF_OFL);
    c.fifocfg = I2Cv2_FIFOCFG_RXBS_4_WORD | I2Cv2_FIFOCFG_TXBS_4_WORD;
    kernel_reset(ST_NONE);
}

static int i2c_init(void)
{
    i2c_reset();
    return mmio_map(PMB8876_I2C_BASE, 0x10000, &i2c_ops, NULL, "i2c");
}

EL71_DEVICE(i2c, .init = i2c_init, .reset = i2c_reset, .prio = 23);
