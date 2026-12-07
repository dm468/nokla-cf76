/* lcd.h — display path of the EL71 (M1-T8, DESIGN §5 "lcd"):
 *   DMAC  F3000000  PL080-like, 8 channels, TC IRQ 36..43, ERR 35            (src/dev/dmac.c)
 *   DIF   F7100000  DIF v2, 8-bit parallel 8080 bus CS1/CD/WR/RD, TX/RX FIFO  (src/dev/dif.c)
 *   JBT6K71 panel on DIF CS1: 16-bit index/param registers, ID 0x7114, GRAM 240x320 -> display.h shadow frame
 *                                                                              (src/dev/jbt6k71.c)
 * Ports of pmb887x-emu dmac.c / dif_v2.c / ssc/lcd_common.c + lcd_jbt6k71.c (GPL-2.0), reduced to what the
 * EL71 firmware does: transfers are synchronous (a DMA/TXD write moves the bytes to the panel at once; DIF STAT.BSY
 * is never set), pixels go straight into the shadow frame (no per-pixel trap: the DMAC reads guest RAM directly).
 *
 * Other device models can hook a DMA request line with dmac_periph_register(): the DMAC then services channels whose
 * SRC/DST peripheral matches.  Everything here runs on thread F. */
#pragma once
#include "el71.h"

/* ---- DMAC ---- */
#define DMAC_BASE_ADDR   0xF3000000u
#define DMAC_IRQ_ERR     35
#define DMAC_IRQ_CH0     36
#define DMAC_NCH         8

/* A peripheral request line (PL080 "peripheral" number 0..15 + AHB master the peripheral sits on). */
typedef struct dmac_periph {
    const char *name;
    /* memory -> peripheral: how many dst-width items the peripheral takes now (flow controller = peripheral:
     * 0 = request not asserted; the packet ends when tx_last() says so). */
    uint32_t (*tx_want)(void *opaque);
    void (*tx_push)(void *opaque, uint32_t val, unsigned width);
    bool (*tx_last)(void *opaque);          /* true after the last item of the current packet was pushed */
    /* peripheral -> memory */
    uint32_t (*rx_avail)(void *opaque);
    uint32_t (*rx_pop)(void *opaque, unsigned width);
    void *opaque;
    /* optional: n items of `width` bytes from plain host-readable memory at once (same effect as n tx_push) */
    void (*tx_push_n)(void *opaque, const void *src, uint32_t n, unsigned width);
} dmac_periph_t;

void dmac_periph_register(unsigned req, const dmac_periph_t *p);
/* second source on the same line, chosen when SCU_DMARS bit[req] = sel (1); dmac_periph_register() = sel 0 */
void dmac_periph_register_sel(unsigned req, unsigned sel, const dmac_periph_t *p);
void dmac_kick(void);                         /* a peripheral changed its request state: rerun channels */
/* stats (also dumped at exit with -v) */
typedef struct dmac_stats {
    uint64_t runs, items, bytes, tc_irqs, lli_loads, unhandled;
} dmac_stats_t;
const dmac_stats_t *dmac_get_stats(void);

/* ---- DIF ---- */
#define DIF_BASE_ADDR    0xF7100000u
#define DIF_DMA_REQ_TX   4
#define DIF_DMA_REQ_RX   5

extern bool dif_px_fast;   /* RGB565 DMA frames straight to jbt_bus_write_px16() (default on; tests compare) */

/* ---- panel bus (DIF -> JBT6K71) ---- */
void jbt_bus_write(bool cmd, uint8_t byte);   /* one WR strobe; cmd = CD pin in "command" state */
void jbt_bus_write_n(bool cmd, const uint8_t *b, unsigned n);   /* n strobes, same CD (DIF FIFO word) */
/* RGB565 GRAM stream fast path: npx pixels (swap 0: the value as stored, 1: byte-swapped) = 2*npx data strobes
 * with the big-endian bytes of each pixel.  Returns false (nothing done) unless the panel is in RGB565 GRAM write
 * mode at a pixel boundary -- the caller then sends the bytes with jbt_bus_write_n(). */
bool jbt_bus_write_px16(const uint16_t *px, unsigned npx, int swap);
uint8_t jbt_bus_read(bool cmd);               /* one RD strobe */
void jbt_bus_read_begin(void);                /* RD becomes active (start of a read transaction) */
void jbt_reset(void);
uint16_t jbt_reg(unsigned idx);
void lcd_flush(void);                         /* end of a frame: display_frame_done() if anything changed (the panel
                                                 calls it when a GRAM window is complete, or 50 ms after the last pixel) */

typedef struct lcd_stats {
    uint64_t cmds, params, pixels, reads, id_reads, flushes;
} lcd_stats_t;
const lcd_stats_t *lcd_get_stats(void);
