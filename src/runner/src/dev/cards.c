/* dev/cards.c — SIM interface with an empty slot (M1-T6b; include/baseband.h, E §3, C §3).
 *
 * SIM F1300000 (register layout and reset values from pmb887x-emu sim.c, GPL-2.0): the card contacts are
 * never answered.  ATR is never received, so the firmware's SIM driver (SIMDD A0578xxx..A057Axxx) times out on
 * its own and reports "no card" (the reference emulator without a chardev behaves the same).  Transmitted
 * bytes complete after one "byte time" (UARTOK); in hardware T=0 mode the 5-byte header is followed by the
 * character timer running out (CHTIMEOUT -> ERR), as with a card pulled out.  RXB is always 0.
 * Events -> SRB (RIS/IMSC/MIS/ICR/ISR) -> VIC 22 ERR / 23 IN / 24 OK.  DMA requests are not modelled.
 *
 * With --sim the SIM driver API never reaches these registers: dev/simdd.c answers SIMDD_PowerOnCard/PerformCommand
 * from the virtual card (simcard.h).
 *
 * MMCI F7300000 / MCI F7301000 (memory card slot): moved to dev/mmc.c (mmc.h). */
#include <stdlib.h>
#include <string.h>
#include "dev.h"
#include "decode.h"
#include "irq.h"
#include "log.h"
#include "pmb_mod.h"
#include "timers.h"
#include "baseband.h"
#include "simcard.h"

/* ================================================================ SIM */
#define SIM_IRQ_MASK (SIM_IMSC_ERR | SIM_IMSC_IN | SIM_IMSC_OK)
#define SIM_BYTE_TIME_NS 1000000ull           /* emu: SCALE_MS per byte */
#define SIM_CARD_CLOCK_HZ 3250000ull
static const int sim_lines[3] = { PMB8876_SIM_ERR_IRQ, PMB8876_SIM_IN_IRQ, PMB8876_SIM_OK_IRQ };

static struct {
    pmod_clc_t clc;
    pmod_srb_t srb;
    uint32_t con, brf, stat, irqen, rxspc, txspc, chtimer, unk3c, unk40, bwt, txb, ins, p3, sw1, sw2;
    unsigned t0_hdr;          /* header bytes sent in the current T=0 instruction */
    bool tx_pending, t0_wait;
    htimer_t *tx_timer, *ch_timer;
    uint64_t tx_bytes;
} sim;

static bool sim_uart_running(void)
{
    return pmod_clc_enabled(&sim.clc) && pmod_clc_rmc(&sim.clc) != 0 &&
           (sim.con & (SIM_CON_SIMEN | SIM_CON_UARTON)) == (SIM_CON_SIMEN | SIM_CON_UARTON);
}
static bool sim_t0_running(void)
{
    return sim_uart_running() && (sim.con & (SIM_CON_SIMT0 | SIM_CON_SIMRST)) == (SIM_CON_SIMT0 | SIM_CON_SIMRST);
}

static void sim_raise(uint32_t st)
{
    sim.stat |= st;
    if ((st & SIM_STAT_UARTOK) && (sim.irqen & SIM_IRQEN_ENOKINT)) pmod_srb_set_isr(&sim.srb, SIM_ISR_OK);
    if ((st & SIM_STAT_PARINT) && (sim.irqen & SIM_IRQEN_ENPAR)) pmod_srb_set_isr(&sim.srb, SIM_ISR_ERR);
    if ((st & SIM_STAT_OVRRUN) && (sim.irqen & SIM_IRQEN_ENOVR)) pmod_srb_set_isr(&sim.srb, SIM_ISR_ERR);
    if ((st & SIM_STAT_T0END) && (sim.irqen & SIM_IRQEN_ENT0END)) pmod_srb_set_isr(&sim.srb, SIM_ISR_ERR);
    if ((st & SIM_STAT_CHTIMEOUT) && (sim.irqen & SIM_IRQEN_ENCHTIMER)) pmod_srb_set_isr(&sim.srb, SIM_ISR_ERR);
}

static void sim_t0_reset(void)
{
    htimer_stop(sim.tx_timer);
    htimer_stop(sim.ch_timer);
    sim.tx_pending = sim.t0_wait = false;
    sim.t0_hdr = 0;
}

/* T=0: after the header the card would send a procedure byte; nobody does -> character timer expires */
static void sim_start_char_timer(void)
{
    if (!sim_t0_running() || (sim.con & SIM_CON_RPTOFF) || !sim.chtimer || !sim.brf) return;
    uint64_t ns = (uint64_t)sim.chtimer * sim.brf * 4 * 1000000000ull / SIM_CARD_CLOCK_HZ;
    sim.t0_wait = true;
    htimer_mod_in(sim.ch_timer, ns);
}
static void sim_char_timeout(void *o)
{
    if (!sim.t0_wait) return;
    sim.t0_wait = false;
    LOGD("sim", "T=0 instruction %02x: no procedure byte (no card) -> CHTIMEOUT", sim.ins & 0xFF);
    sim_raise(SIM_STAT_CHTIMEOUT);
}

static void sim_tx_done(void *o)
{
    if (!sim.tx_pending) return;
    sim.tx_pending = false;
    sim_raise(SIM_STAT_UARTOK);
    if (sim_t0_running() && ++sim.t0_hdr == 5) sim_start_char_timer();
}

static void sim_write_txb(uint32_t v)
{
    if (!sim_uart_running()) return;
    if (sim.tx_pending) { sim_raise(SIM_STAT_OVRRUN); return; }
    sim.txb = v & 0xFF;
    sim.tx_bytes++;
    sim.tx_pending = true;
    htimer_mod_in(sim.tx_timer, SIM_BYTE_TIME_NS);
}

static uint32_t sim_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = 0;
    switch (a) {
    case SIM_CLC: v = pmod_clc_get(&sim.clc); break;
    case SIM_ID: v = 0xF000C032; break;
    case SIM_CON: v = sim.con; break;
    case SIM_BRF: v = sim.brf; break;
    case SIM_STAT: v = sim.stat; break;           /* SIMDET (presence input) stays 0: no card */
    case SIM_IRQEN: v = sim.irqen; break;
    case SIM_RXSPC: v = sim.rxspc; break;
    case SIM_TXSPC: v = sim.txspc; break;
    case SIM_CHTIMER: v = sim.chtimer; break;
    case SIM_UNK3C: v = sim.unk3c; break;
    case SIM_UNK40: v = sim.unk40; break;
    case SIM_BWT: v = sim.bwt; break;
    case SIM_TXB: v = sim.txb; break;
    case SIM_RXB: v = 0; break;                   /* nothing ever received (no ATR) */
    case SIM_INS: v = sim.ins; break;
    case SIM_P3: v = sim.p3; break;
    case SIM_SW1: v = sim.sw1; break;
    case SIM_SW2: v = sim.sw2; break;
    case SIM_IMSC: v = pmod_srb_imsc(&sim.srb); break;
    case SIM_RIS: v = pmod_srb_ris(&sim.srb); break;
    case SIM_MIS: v = pmod_srb_mis(&sim.srb); break;
    case SIM_DMAE: v = sim.srb.dmae; break;
    case SIM_ICR: case SIM_ISR: v = 0; break;
    default:
        if (log_once(0x51300000000ull | a)) LOGI("sim", "read of unknown SIM reg +%02x pc=%08x", a, bus_cur_pc);
        break;
    }
    return pmod_rd_sub(v, off, size);
}

static void sim_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    uint32_t v = pmod_wr_sub(sim_read(NULL, a, 4), off, val, size);
    switch (a) {
    case SIM_CLC:
        pmod_clc_set(&sim.clc, v);
        if (!pmod_clc_enabled(&sim.clc)) sim_t0_reset();
        break;
    case SIM_CON: {
        bool was_t0 = sim_t0_running(), was_rst = sim.con & SIM_CON_SIMRST;
        sim.con = v & 0xFFFF;
        if (!sim_uart_running() || was_t0 != sim_t0_running()) sim_t0_reset();
        if ((sim.con & SIM_CON_SIMRST) && !was_rst && (sim.con & SIM_CON_SIMEN) && log_once(0x51300000001ull))
            LOGI("sim", "card reset released (CON=%04x): no card in the slot, no ATR will come", sim.con);
        break;
    }
    case SIM_BRF: sim.brf = v & SIM_BRF_BRF; break;
    case SIM_IRQEN: sim.irqen = v & 0x7F; break;
    case SIM_RXSPC: sim.rxspc = v & SIM_RXSPC_RXSPC; break;
    case SIM_TXSPC: sim.txspc = v & SIM_TXSPC_TXSPC; break;
    case SIM_CHTIMER: sim.chtimer = v & SIM_CHTIMER_CHTIMER; break;
    case SIM_UNK3C: sim.unk3c = v & SIM_UNK3C_VALUE; break;
    case SIM_UNK40: sim.unk40 = v & SIM_UNK40_VALUE; break;
    case SIM_BWT: sim.bwt = v & SIM_BWT_BWT; break;
    case SIM_TXB: sim_write_txb(v); break;
    case SIM_INS:                                  /* new T=0 instruction: header follows */
        sim.ins = v & (SIM_INS_INS | SIM_INS_INSDIR);
        sim.t0_hdr = 0;
        sim.t0_wait = false;
        htimer_stop(sim.ch_timer);
        break;
    case SIM_P3: sim.p3 = v & SIM_P3_P3; break;
    case SIM_SW1: sim.sw1 = v & SIM_SW1_SW1; break;
    case SIM_SW2: sim.sw2 = v & SIM_SW2_SW2; break;
    case SIM_IMSC: pmod_srb_set_imsc(&sim.srb, v & SIM_IRQ_MASK); break;
    case SIM_ICR:
        pmod_srb_set_icr(&sim.srb, v & SIM_IRQ_MASK);
        if (v & SIM_ICR_OK) sim.stat &= ~SIM_STAT_UARTOK;
        if (v & SIM_ICR_ERR) sim.stat &= ~(SIM_STAT_PARINT | SIM_STAT_OVRRUN | SIM_STAT_T0END | SIM_STAT_CHTIMEOUT);
        break;
    case SIM_ISR: pmod_srb_set_isr(&sim.srb, v & SIM_IRQ_MASK); break;
    case SIM_DMAE: sim.srb.dmae = v & SIM_DMAE_OK; break;
    case SIM_ID: case SIM_STAT: case SIM_RXB: case SIM_RIS: case SIM_MIS: break;
    default:
        if (log_once(0x51310000000ull | a)) LOGI("sim", "write of unknown SIM reg +%02x <- %x pc=%08x", a, val, bus_cur_pc);
        break;
    }
}
static const mmio_ops_t sim_ops = { sim_read, sim_write };

static void sim_reset(void)
{
    if (sim.tx_timer) sim_t0_reset();
    pmod_clc_init(&sim.clc);
    pmod_clc_set(&sim.clc, MOD_CLC_DISR);
    pmod_srb_init(&sim.srb, sim_lines, 3);
    sim.con = 0; sim.brf = 0x5D; sim.stat = 0; sim.irqen = 0; sim.rxspc = 0x28; sim.txspc = 0;
    sim.chtimer = 0x2580; sim.unk3c = sim.unk40 = 0; sim.bwt = 0x3C0B;
    sim.txb = sim.ins = sim.p3 = sim.sw1 = sim.sw2 = 0;
    sim.t0_hdr = 0;
    sim.tx_pending = sim.t0_wait = false;
}

/* ================================================================ registration */
static void cards_reset(void)
{
    sim_reset();
}

static int cards_init(void)
{
    sim.tx_timer = htimer_new("sim-tx", sim_tx_done, NULL);
    sim.ch_timer = htimer_new("sim-chtimer", sim_char_timeout, NULL);
    if (mmio_map(PMB8876_SIM_BASE, SIM_IO_SIZE, &sim_ops, NULL, "sim")) return -1;
    cards_reset();
    return 0;
}

static void cards_fini(void)
{
    simdd_report();
    if (sim.tx_bytes)
        LOGI("cards", "SIM: %llu bytes sent to the empty slot", (unsigned long long)sim.tx_bytes);
}

EL71_DEVICE(cards, .init = cards_init, .reset = cards_reset, .fini = cards_fini, .prio = 30);
