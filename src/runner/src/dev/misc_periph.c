/* dev/misc_periph.c — peripherals the EL71 boot touches but does not need for real (M1-T6a, DESIGN §5 class 2):
 *   USART0 F1000000 (IRQ 4-11, AC cable: AT/trace), USART1 F1800000 (IRQ 26-33, Bluetooth), SSC F1100000 (IRQ 12-15),
 *   USB F2200000 (IRQ 25, no cable), USIF F7500000 (BT HCI), CIF F7000000 (camera), MMICIF F8000000 (no chip)
 *   -> register files: CLC (DISR->DISS), ID from the pmb887x-emu module table, status/FIFO registers read "idle/empty".
 *   USART/SSC: a TXB/TB write "transmits" at once (TX + TB events through the module SRB), RX is always empty.
 *   USART0 output is collected into lines and logged at debug level ("uart0" tag).
 * Empty windows mapped by the firmware MMU but without any model (C §1, R9): F3300000, F7200000, F7400000,
 *   F9000000, FA000000, FB000000 (16 MB each) and C0000000 (1 MB): read 0, writes ignored, the first access of every
 *   (pc, addr) pair is journaled at INFO. */
#include <stdlib.h>
#include <string.h>
#include "dev.h"
#include "decode.h"
#include "log.h"
#include "pmb_mod.h"
#include "sysregs.h"

/* ---------------------------------------------------------------- generic register file */
typedef struct rdev rdev_t;
struct rdev {
    const char *name;
    uint32_t base, size, id, clc_off, id_off;
    uint32_t *w;
    pmod_clc_t clc;
    /* returns true if handled; *v = value */
    bool (*rd)(rdev_t *d, uint32_t a, uint32_t *v);
    bool (*wr)(rdev_t *d, uint32_t a, uint32_t v);
    pmod_srb_t srb;
    int lines[8];
    int uart;              /* USART index for TX capture, -1 otherwise */
    char line[256];
    unsigned nline;
    uint64_t tx_bytes;
};

static uint32_t rdev_read(void *o, uint32_t off, unsigned size)
{
    rdev_t *d = o;
    uint32_t a = off & ~3u, v;
    if (a == d->clc_off) v = pmod_clc_get(&d->clc);
    else if (a == d->id_off) v = d->id;
    else if (!d->rd || !d->rd(d, a, &v)) v = d->w[a / 4];
    return pmod_rd_sub(v, off, size);
}

static void rdev_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    rdev_t *d = o;
    uint32_t a = off & ~3u;
    uint32_t v = pmod_wr_sub(a == d->clc_off ? pmod_clc_get(&d->clc) : d->w[a / 4], off, val, size);
    if (a == d->clc_off) { pmod_clc_set(&d->clc, v); return; }
    if (a == d->id_off) return;
    if (d->wr && d->wr(d, a, v)) return;
    d->w[a / 4] = v;
}
static const mmio_ops_t rdev_ops = { rdev_read, rdev_write };

static int rdev_map(rdev_t *d)
{
    d->w = calloc(d->size / 4, 4);
    pmod_clc_init(&d->clc);
    return mmio_map(d->base, d->size, &rdev_ops, d, d->name);
}

/* common SRB register block (USART: IMSC 64 RIS 68 MIS 6C ICR 70 ISR 74 DMAE 78; SSC: 48..5C) */
static bool srb_rd(rdev_t *d, uint32_t a, uint32_t imsc_off, uint32_t *v)
{
    if (a == imsc_off) { *v = pmod_srb_imsc(&d->srb); return true; }
    if (a == imsc_off + 4) { *v = pmod_srb_ris(&d->srb); return true; }
    if (a == imsc_off + 8) { *v = pmod_srb_mis(&d->srb); return true; }
    if (a == imsc_off + 12 || a == imsc_off + 16) { *v = 0; return true; }
    return false;
}
static bool srb_wr(rdev_t *d, uint32_t a, uint32_t imsc_off, uint32_t v)
{
    if (a == imsc_off) { pmod_srb_set_imsc(&d->srb, v); return true; }
    if (a == imsc_off + 4 || a == imsc_off + 8) return true;
    if (a == imsc_off + 12) { pmod_srb_set_icr(&d->srb, v); return true; }
    if (a == imsc_off + 16) { pmod_srb_set_isr(&d->srb, v); return true; }
    return false;
}

/* ---------------------------------------------------------------- USART */
static void uart_putc(rdev_t *d, uint8_t ch)
{
    d->tx_bytes++;
    if (ch == '\n' || ch == '\r' || d->nline >= sizeof d->line - 1) {
        if (d->nline) { d->line[d->nline] = 0; LOGD(d->uart ? "uart1" : "uart0", "%s", d->line); }
        d->nline = 0;
        if (ch == '\n' || ch == '\r') return;
    }
    d->line[d->nline++] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : '.';
}

static bool usart_rd(rdev_t *d, uint32_t a, uint32_t *v)
{
    switch (a) {
    case USART_RXB: *v = 0; return true;          /* nothing ever received */
    case USART_FSTAT: *v = 0; return true;        /* TX and RX FIFOs empty */
    case USART_WHBABSTAT: *v = 0; return true;
    }
    return srb_rd(d, a, USART_IMSC, v);
}
static bool usart_wr(rdev_t *d, uint32_t a, uint32_t v)
{
    if (a == USART_TXB) {
        d->w[a / 4] = v;
        uart_putc(d, v & 0xFF);
        pmod_srb_set_isr(&d->srb, USART_ISR_TB | USART_ISR_TX);   /* sent at once */
        return true;
    }
    return srb_wr(d, a, USART_IMSC, v);
}

/* ---------------------------------------------------------------- SSC */
static bool ssc_rd(rdev_t *d, uint32_t a, uint32_t *v)
{
    switch (a) {
    case SSC_CON:      /* enabled: status view (bit count 0, no error/busy flags), as emu with idle status */
        *v = d->w[a / 4];
        if (*v & SSC_CON_EN) *v &= ~(SSC_CON_BC | 0x1F00u);
        return true;
    case SSC_RB: *v = 0; return true;
    case SSC_FSTAT: *v = 0; return true;
    }
    return srb_rd(d, a, SSC_IMSC, v);
}
static bool ssc_wr(rdev_t *d, uint32_t a, uint32_t v)
{
    if (a == SSC_TB) {
        d->w[a / 4] = v;
        if (log_once(0x55C0000000ull)) LOGI("ssc", "first TB write %04x pc=%08x (data discarded)", v, bus_cur_pc);
        pmod_srb_set_isr(&d->srb, SSC_ISR_TX);
        return true;
    }
    return srb_wr(d, a, SSC_IMSC, v);
}

/* ---------------------------------------------------------------- USB / USIF / CIF / MMICIF */
static bool usb_rd(rdev_t *d, uint32_t a, uint32_t *v)
{
    /* interrupt status registers (W1C on hardware): nothing happens without a cable */
    if (a >= USB_GLOBAL_INT_STATUS && a <= USB_EP_B_INT_ENABLE_HIGH && !(a & 4)) { *v = 0; return true; }
    if (a == USB_FRAME_NUMBER_LOW || a == USB_FRAME_NUMBER_HIGH) { *v = 0; return true; }
    return false;
}
static bool usif_rd(rdev_t *d, uint32_t a, uint32_t *v)
{
    switch (a) {
    case USIF_TPS: *v = d->w[a / 4] & ~0x3FFFu; return true;     /* nothing left to send */
    case USIF_FIFO_STAT: *v = 0; return true;
    case USIF_MODEM_STAT: *v = 0; return true;
    }
    if (a >= USIF_RXD && a < USIF_RXD + 0x4000) { *v = 0; return true; }
    return false;
}
static bool usif_wr(rdev_t *d, uint32_t a, uint32_t v)
{
    if (a >= USIF_TXD && a < USIF_TXD + 0x4000) {
        if (log_once(0x0515000000ull)) LOGI("usif", "first TXD write %08x pc=%08x (data discarded)", v, bus_cur_pc);
        return true;
    }
    return false;
}

static rdev_t usart0 __attribute__((unused)) = { .name = "usart0", .base = PMB8876_USART0_BASE, .size = 0x100, .id = 0x000044F1,
                         .id_off = USART_ID, .rd = usart_rd, .wr = usart_wr, .uart = 0,
                         .lines = { 4, 5, 6, 7, 8, 9, 10, 11 } };
static rdev_t usart1 __attribute__((unused)) = { .name = "usart1", .base = PMB8876_USART1_BASE, .size = 0x100, .id = 0x000044F1,
                         .id_off = USART_ID, .rd = usart_rd, .wr = usart_wr, .uart = 1,
                         .lines = { 26, 27, 28, 29, 30, 31, 32, 33 } };
static rdev_t ssc = { .name = "ssc", .base = PMB8876_SSC_BASE, .size = 0x100, .id = 0x00004531, .id_off = SSC_ID,
                      .rd = ssc_rd, .wr = ssc_wr, .uart = -1, .lines = { 12, 13, 14, 15 } };
static rdev_t usb = { .name = "usb", .base = PMB8876_USB_BASE, .size = 0x1000, .id = 0xF047C012, .clc_off = USB_CLC,
                      .id_off = USB_ID, .rd = usb_rd, .uart = -1 };
static rdev_t usif = { .name = "usif", .base = PMB8876_USIF_BASE, .size = 0x10000, .id = 0xF051C012, .id_off = 0x08,
                       .rd = usif_rd, .wr = usif_wr, .uart = -1 };
static rdev_t cif = { .name = "cif", .base = PMB8876_CIF_BASE, .size = 0x200, .id = 0, .id_off = CIF_ID,
                      .uart = -1 };
static rdev_t mmicif = { .name = "mmicif", .base = PMB8876_MMICIF_BASE, .size = 0x200, .id = 0xF053C012,
                         .id_off = 0x08, .uart = -1 };

/* ---------------------------------------------------------------- empty windows */
typedef struct { uint32_t base, size; const char *name; uint64_t n; } ewin_t;
static ewin_t ewins[] = {
    { 0xF3300000, 0x100000, "win-f33" }, { 0xF7200000, 0x100000, "win-f72" }, { 0xF7400000, 0x100000, "win-f74" },
    { 0xF9000000, 0x1000000, "win-f9" }, { 0xFA000000, 0x1000000, "win-fa" }, { 0xFB000000, 0x1000000, "win-fb" },
    { 0xC0000000, 0x100000, "win-c0" },
};
static uint32_t ewin_read(void *o, uint32_t off, unsigned size)
{
    ewin_t *w = o;
    w->n++;
    if (log_once(((uint64_t)bus_cur_pc << 32) | (w->base + off)))
        LOGI("mmio", "%s: R%u %08x pc=%08x -> 0 (empty window)", w->name, size * 8, w->base + off, bus_cur_pc);
    return 0;
}
static void ewin_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    ewin_t *w = o;
    w->n++;
    if (log_once(((uint64_t)bus_cur_pc << 32) | (w->base + off) | 1))
        LOGI("mmio", "%s: W%u %08x <- %08x pc=%08x (ignored, empty window)", w->name, size * 8, w->base + off, val,
             bus_cur_pc);
}
static const mmio_ops_t ewin_ops = { ewin_read, ewin_write };

/* ---------------------------------------------------------------- registration */
/* USART0 is modelled by dev/cable.c (data cable as a TCP stream), USART1 by dev/btuart.c (Bluetooth);
 * the stubs above stay unused */
static rdev_t *const rdevs[] = { &ssc, &usb, &usif, &cif, &mmicif };

static void misc_reset(void)
{
    for (unsigned i = 0; i < ARRAY_SIZE(rdevs); i++) {
        rdev_t *d = rdevs[i];
        if (d->w) memset(d->w, 0, d->size);
        pmod_clc_init(&d->clc);
        int n = 0;
        while (n < 8 && d->lines[n]) n++;
        pmod_srb_init(&d->srb, d->lines, n);
        d->nline = 0;
    }
}

static void misc_fini(void)
{
    /* the USART stubs (only ones with TX capture) are unused: USART0 -> dev/cable.c, USART1 -> dev/btuart.c */
}

static int misc_init(void)
{
    for (unsigned i = 0; i < ARRAY_SIZE(rdevs); i++)
        if (rdev_map(rdevs[i])) return -1;
    misc_reset();
    for (unsigned i = 0; i < ARRAY_SIZE(ewins); i++)
        if (mmio_map(ewins[i].base, ewins[i].size, &ewin_ops, &ewins[i], ewins[i].name)) return -1;
    return 0;
}

EL71_DEVICE(misc_periph, .init = misc_init, .reset = misc_reset, .fini = misc_fini, .prio = 25);
