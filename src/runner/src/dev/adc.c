/* dev/adc.c — ADC F4C00000 (IRQ 70/71).  M1-T6a.  Port of pmb887x-emu adc.c (GPL-2.0) incl. its board inputs
 * (siemens-sg2-elka.toml [analog]): M_0 = 9300 Ohm, M_1 = divider 330k/220k from 3700 mV (battery 3.7 V),
 * M_7 = 14800 Ohm, M_9 = 15000 Ohm.  Conversions complete synchronously on START (no polling loop).
 * The virtual channel numbers are kept bug-compatible with the emu (M9/M10/M0-M9(B) at 0x10/0x11/0x18, so the
 * hardware codes 0x0A/0x0B/0x12 read mid-scale 0x800), because the emu is the reference that boots to idle. */
#include <string.h>
#include "dev.h"
#include "decode.h"
#include "log.h"
#include "pmb_mod.h"
#include "sysregs.h"

#define CPU_VCC_MV   2650
#define REF_MV       1000
#define NINPUTS      11
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))

enum { IN_M0, IN_M1, IN_M2, IN_M3, IN_M4, IN_M5, IN_M6, IN_M7, IN_M8, IN_M9, IN_M10 };
enum { CH_NORMAL, CH_DIFF };

typedef struct { const char *name; uint8_t gain; int8_t pol_a, pol_b; uint8_t type, in_a, in_b; } chcfg_t;
static const chcfg_t chcfg[256] = {
    [0x01] = { "+M0", 50, 1, 1, CH_NORMAL, IN_M0, IN_M0 },
    [0x02] = { "+M1", 44, 1, 1, CH_NORMAL, IN_M1, IN_M1 },
    [0x03] = { "+M2", 50, 1, 1, CH_NORMAL, IN_M2, IN_M2 },
    [0x08] = { "-M7", 100, -1, -1, CH_NORMAL, IN_M7, IN_M7 },
    [0x09] = { "-M8", 50, -1, -1, CH_NORMAL, IN_M8, IN_M8 },
    [0x10] = { "-M9", 50, -1, -1, CH_NORMAL, IN_M9, IN_M9 },
    [0x11] = { "-M10", 50, 1, 1, CH_NORMAL, IN_M10, IN_M10 },
    [0x0C] = { "+M0,-M9(A)", 50, 1, -1, CH_DIFF, IN_M0, IN_M9 },
    [0x18] = { "+M0,-M9(B)", 100, 1, -1, CH_DIFF, IN_M0, IN_M9 },
};

typedef struct { int type; uint32_t r1, r2, value; } adc_in_t;

static struct {
    pmod_clc_t clc;
    pmod_src_t src[2];
    uint32_t pllcon, con0, con1, stat;
    uint16_t data[8];
    adc_in_t in[NINPUTS];
    uint64_t conversions;
} adc;

void adc_set_input(unsigned n, int type, uint32_t r1, uint32_t r2, uint32_t value_mv)
{
    if (n < NINPUTS) adc.in[n] = (adc_in_t){ type, r1, r2, value_mv };
}

uint64_t adc_conversions(void) { return adc.conversions; }   /* hwlink dump */

static int32_t input_mv(unsigned n, uint32_t current)
{
    const adc_in_t *in = &adc.in[n];
    switch (in->type) {
    case ADC_IN_DIVIDER: return (int32_t)DIV_ROUND_UP(in->value * in->r2, in->r1 + in->r2);
    case ADC_IN_RESISTOR: return current ? (int32_t)DIV_ROUND_UP(current * in->r1, 1000) : 0;
    case ADC_IN_VOLTAGE: return (int32_t)in->value;
    default: break;
    }
    return current > 0 ? CPU_VCC_MV : 0;
}

static uint32_t ch_current(void)
{
    static const uint16_t ua[8] = { 0, 30, 60, 90, 120, 150, 180, 210 };
    return ua[(adc.con1 & ADC_CTRL_TC) >> ADC_CTRL_TC_SHIFT];
}

static uint16_t read_channel(void)
{
    unsigned ch = (adc.con1 & ADC_CTRL_MX) >> ADC_CTRL_MX_SHIFT;
    uint32_t ia = ch_current(), ib = ia;
    const chcfg_t *c = &chcfg[ch];
    if (ia && c->in_a == IN_M9) ia = 60;     /* real hardware: M9 only has the 60 uA mode */
    if (ib && c->in_b == IN_M9) ib = 60;
    int32_t v;
    if (c->type == CH_DIFF) v = input_mv(c->in_a, ia) * c->pol_a + input_mv(c->in_b, ib) * c->pol_b;
    else v = input_mv(c->in_a, ia) * c->pol_a;
    if (c->gain != 100) v = DIV_ROUND_UP(v * (int32_t)c->gain, 100);
    if (v > REF_MV) v = REF_MV;
    if (v < -REF_MV) v = -REF_MV;
    if (adc.con1 & ADC_CTRL_INV) v = -v;
    uint16_t r = (uint16_t)DIV_ROUND_UP((v + REF_MV) * 0xFFF, REF_MV * 2);
    if (log_once(0xADC000000000ull | (uint64_t)adc.con1 << 8 | ch))
        LOGD("adc", "ch %02x (%s) I=%u uA -> %d mV -> %03x", ch, c->name ? c->name : "?", ia, v, r);
    return r;
}

static void start_conversion(void)
{
    uint32_t bufsize = (adc.con1 & ADC_CTRL_BUFSIZE) >> ADC_CTRL_BUFSIZE_SHIFT;
    bool rep = (adc.con1 & ADC_CTRL_FREQ) != ADC_CTRL_FREQ_SINGLE_SHOT;
    uint32_t n = rep ? bufsize + 1 : 1;
    for (uint32_t i = 0; i < n; i++) adc.data[i] = read_channel();
    adc.conversions++;
    adc.stat = rep ? n - 1 : 0;
    if (rep || bufsize == 0) {
        adc.stat |= ADC_STAT_READY;
        pmod_src_trigger(&adc.src[0]);
    }
    if (adc.con1 & ADC_CTRL_ENSTOP) adc.con1 &= ~ADC_CTRL_START;
}

static uint32_t adc_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = 0;
    switch (a) {
    case ADC_CLC: v = pmod_clc_get(&adc.clc); break;
    case ADC_ID: v = 0xF024C021; break;
    case ADC_STAT: v = adc.stat; break;
    case ADC_CLK: v = adc.pllcon; break;
    case ADC_ANA_CTRL: v = adc.con0; break;
    case ADC_CTRL: v = adc.con1; break;
    case ADC_SRC0: v = pmod_src_get(&adc.src[0]); break;
    case ADC_SRC1: v = pmod_src_get(&adc.src[1]); break;
    default:
        if (a >= ADC_DATA0 && a <= ADC_DATA7) {
            v = adc.data[(a - ADC_DATA0) / 4];
            adc.stat &= ~ADC_STAT_READY;
        } else if (log_once(((uint64_t)bus_cur_pc << 32) | (PMB8876_ADC_BASE + a)))
            LOGW("adc", "unmodelled R %08x pc=%08x", PMB8876_ADC_BASE + a, bus_cur_pc);
    }
    return pmod_rd_sub(v, off, size);
}

static void adc_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (size != 4) val = pmod_wr_sub(adc_read(o, a, 4), off, val, size);
    switch (a) {
    case ADC_CLC: pmod_clc_set(&adc.clc, val); break;
    case ADC_CLK: adc.pllcon = val; break;
    case ADC_ANA_CTRL: adc.con0 = val; break;
    case ADC_CTRL:
        adc.con1 = val;
        if ((adc.con1 & ADC_CTRL_ADCON) && (adc.con1 & ADC_CTRL_START)) start_conversion();
        break;
    case ADC_SRC0: pmod_src_set(&adc.src[0], val); break;
    case ADC_SRC1: pmod_src_set(&adc.src[1], val); break;
    default:
        if (log_once(((uint64_t)bus_cur_pc << 32) | (PMB8876_ADC_BASE + a) | 1))
            LOGW("adc", "unmodelled W %08x <- %08x pc=%08x", PMB8876_ADC_BASE + a, val, bus_cur_pc);
    }
}
static const mmio_ops_t adc_ops = { adc_read, adc_write };

static void adc_reset(void)
{
    adc_in_t keep[NINPUTS];
    memcpy(keep, adc.in, sizeof keep);
    memset(&adc, 0, sizeof adc);
    memcpy(adc.in, keep, sizeof keep);
    pmod_clc_init(&adc.clc);
    pmod_src_init(&adc.src[0], PMB8876_ADC_INT0_IRQ);
    pmod_src_init(&adc.src[1], PMB8876_ADC_INT1_IRQ);
}

static int adc_init(void)
{
    memset(&adc, 0, sizeof adc);
    adc_set_input(IN_M0, ADC_IN_RESISTOR, 9300, 0, 0);
    adc_set_input(IN_M1, ADC_IN_DIVIDER, 330000, 220000, 3700);
    adc_set_input(IN_M7, ADC_IN_RESISTOR, 14800, 0, 0);
    adc_set_input(IN_M9, ADC_IN_RESISTOR, 15000, 0, 0);
    adc_reset();
    return mmio_map(PMB8876_ADC_BASE, ADC_IO_SIZE, &adc_ops, NULL, "adc");
}

EL71_DEVICE(adc, .init = adc_init, .reset = adc_reset, .prio = 22);
