/* dev/scu.c — EBU (F0000000), SCU (F4400000), CGU (F4500000), SCCU (F4600000).  M1-T6a, DESIGN §5 "sysregs".
 * Ported from pmb887x-emu ebu.c / scu.c / pll.c / sccu.c (GPL-2.0) with these deliberate differences:
 *  - EBU: no memory remapping (the process map is fixed, DESIGN §2.2); ADDRSEL/BUSCON changes are journaled.
 *  - SCU: watchdog password/ENDINIT state machine kept (drivers read it back), but it never fires (WDT ignored);
 *    RST_CON software reset -> runner exit EXIT_GUEST_RESET; EMU_ID reads 0 (not the QEMU magic).
 *    EXTI0-7 edges are real (scu_exti_input, used by the GPIO model for the slider/flip).
 *  - CGU: PLL locks immediately (no 10 us timer), so lock polls finish on the first read.
 *  - SCCU: sleep timer on htimer (wake IRQ 64); SCCTRL commands complete immediately.
 * Unknown offsets: read 0 / write stored, journaled once per (pc, addr) — never exit like the emu does. */
#include <string.h>
#include "dev.h"
#include "decode.h"
#include "irq.h"
#include "log.h"
#include "timers.h"
#include "pmb_mod.h"
#include "sysregs.h"

#define XTAL_HZ   26000000u
#define FRTC_HZ   32768u

static void unk_access(const char *blk, uint32_t addr, bool wr, uint32_t val, unsigned size)
{
    if (log_once(((uint64_t)bus_cur_pc << 32) | addr | (wr ? 1 : 0) | 0x8000000000000000ull)) {
        if (wr) LOGW(blk, "unmodelled W%u %08x <- %08x pc=%08x (stored)", size * 8, addr, val, bus_cur_pc);
        else    LOGW(blk, "unmodelled R%u %08x pc=%08x", size * 8, addr, bus_cur_pc);
    }
}

/* ======================================================================== CGU */
static struct {
    pmod_src_t src;
    uint32_t osc, con0, con1, con2, con3;
    bool locked;
    uint32_t fsys, fstm, fcpu, fahb;
    uint32_t junk[CGU_IO_SIZE / 4];
} cgu;

static uint32_t pll_freq(void)
{
    uint32_t ndiv = (cgu.osc & CGU_OSC_NDIV) >> CGU_OSC_NDIV_SHIFT;
    uint32_t mdiv = (cgu.osc & CGU_OSC_MDIV) >> CGU_OSC_MDIV_SHIFT;
    return (uint32_t)((uint64_t)XTAL_HZ * (ndiv + 1) / (mdiv + 1));
}
static uint32_t ahb_div(uint32_t f, uint32_t k1, uint32_t k2)
{
    if (!f) return 0;
    if (!k1) return f / 8;
    return (uint32_t)((uint64_t)f * 12 / (k1 * 6 + k2));
}
static uint32_t cgu_calc_ahb(void)
{
    unsigned ph;
    switch (cgu.con1 & CGU_CON1_AHB_CLKSEL) {
    case CGU_CON1_AHB_CLKSEL_BYPASS: return XTAL_HZ;
    case CGU_CON1_AHB_CLKSEL_PLL: return pll_freq();
    case CGU_CON1_AHB_CLKSEL_PHASE1: ph = 0; break;
    case CGU_CON1_AHB_CLKSEL_PHASE2: ph = 1; break;
    case CGU_CON1_AHB_CLKSEL_PHASE3: ph = 2; break;
    case CGU_CON1_AHB_CLKSEL_PHASE4: ph = 3; break;
    default: return 0;
    }
    uint32_t cfg = (cgu.con0 >> (8 * ph)) & 0xFF;     /* PHASEn_CONFIG: K2 bits 0-2, K1 bits 3-6 */
    return ahb_div(pll_freq(), (cfg >> 3) & 0xF, cfg & 7);
}
static void cgu_update(void)
{
    uint32_t sel = cgu.con1 & CGU_CON1_FSYS_CLKSEL;
    uint32_t fsys = sel == CGU_CON1_FSYS_CLKSEL_DISABLE ? 0 : sel == CGU_CON1_FSYS_CLKSEL_PLL ? pll_freq() / 2 : XTAL_HZ;
    uint32_t fstm = (cgu.con1 & CGU_CON1_FSTM_DIV_EN)
        ? XTAL_HZ / (1u << ((cgu.con1 & CGU_CON1_FSTM_DIV) >> CGU_CON1_FSTM_DIV_SHIFT)) : XTAL_HZ;
    uint32_t fahb = cgu_calc_ahb();
    uint32_t fcpu = (cgu.con2 & CGU_CON2_CPU_DIV_EN)
        ? fahb / (((cgu.con2 & CGU_CON2_CPU_DIV) >> CGU_CON2_CPU_DIV_SHIFT) + 1) : fahb;
    if (fsys != cgu.fsys || fstm != cgu.fstm || fahb != cgu.fahb || fcpu != cgu.fcpu)
        LOGI("cgu", "clocks: fCPU %u fAHB %u fSYS %u fSTM %u Hz (pc=%08x)", fcpu, fahb, fsys, fstm, bus_cur_pc);
    cgu.fsys = fsys; cgu.fstm = fstm; cgu.fahb = fahb; cgu.fcpu = fcpu;
}

uint32_t cgu_fosc(void) { return XTAL_HZ; }
uint32_t cgu_fsys(void) { return cgu.fsys; }
uint32_t cgu_fcpu(void) { return cgu.fcpu; }
uint32_t cgu_fahb(void) { return cgu.fahb; }
uint32_t cgu_fstm(void) { return cgu.fstm; }

static uint32_t cgu_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v;
    switch (a) {
    case 0x08: v = 0x00000001; break;          /* module table: CGU id 0x00000001 */
    case CGU_OSC:  v = cgu.osc; break;
    case CGU_CON0: v = cgu.con0; break;
    case CGU_CON1: v = cgu.con1; break;
    case CGU_CON2: v = cgu.con2; break;
    case CGU_CON3: v = cgu.con3; break;
    case CGU_STAT: v = cgu.locked ? CGU_STAT_LOCK : 0; break;
    case CGU_SRC:  v = pmod_src_get(&cgu.src); break;
    default: v = cgu.junk[a / 4]; unk_access("cgu", PMB8876_CGU_BASE + off, false, 0, size); break;
    }
    return pmod_rd_sub(v, off, size);
}

static void cgu_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    switch (a) {
    case CGU_OSC: {
        uint32_t old = cgu.osc;
        cgu.osc = pmod_wr_sub(cgu.osc, off, val, size);
        if (!(cgu.osc & CGU_OSC_PLL_POWER_UP)) cgu.locked = false;
        else if (((old ^ cgu.osc) & (CGU_OSC_PLL_POWER_UP | CGU_OSC_NDIV | CGU_OSC_MDIV)) || !cgu.locked) {
            cgu.locked = true;                  /* immediate lock (emu: 10 us timer) */
            pmod_src_trigger(&cgu.src);
        }
        break;
    }
    case CGU_CON0: cgu.con0 = pmod_wr_sub(cgu.con0, off, val, size); break;
    case CGU_CON1: cgu.con1 = pmod_wr_sub(cgu.con1, off, val, size); break;
    case CGU_CON2: cgu.con2 = pmod_wr_sub(cgu.con2, off, val, size); break;
    case CGU_CON3: cgu.con3 = pmod_wr_sub(cgu.con3, off, val, size); break;
    case CGU_SRC:  pmod_src_set(&cgu.src, pmod_wr_sub(pmod_src_get(&cgu.src), off, val, size)); break;
    default:
        cgu.junk[a / 4] = pmod_wr_sub(cgu.junk[a / 4], off, val, size);
        unk_access("cgu", PMB8876_CGU_BASE + off, true, val, size);
        break;
    }
    cgu_update();
}
static const mmio_ops_t cgu_ops = { cgu_read, cgu_write };

static void cgu_reset(void)
{
    memset(&cgu, 0, sizeof cgu);
    pmod_src_init(&cgu.src, PMB8876_CGU_IRQ);
    cgu.osc = 0x01070001;      /* emu reset: PLL on, N=7 M=1 -> 104 MHz */
    cgu.con0 = 0x22000012;
    cgu.locked = true;
    cgu.fsys = XTAL_HZ;
    int save = log_level; log_level = LOG_WARN; cgu_update(); log_level = save;
}

/* ======================================================================== SCCU */
static struct {
    pmod_clc_t clc;
    pmod_src_t src[2];             /* 0 = UNK (63), 1 = WAKE (64) */
    bool irq_fired, enabled;
    uint32_t timer_freq;
    uint64_t start;
    uint32_t spcr, slpctrl, refin, ref, nqtz, scctrl, wait, hwwakeup, sccuclksta, sccumsta, timer_cnt, tdmini;
    htimer_t *timer;
    uint32_t junk[SCCU_IO_SIZE / 4];
} sccu;

/* power diagnostics: does the firmware try L1 deep sleep (SCCU sleep timer / UC sleep)?  Printed at exit. */
static uint64_t sccu_n_refen, sccu_n_slpen, sccu_n_ucslp, sccu_max_tdmini;
static void sccu_stats(void)
{
    LOGI("sccu", "sleep use: calibrations %llu, sleep timer starts %llu (longest TDMINI %llu ticks), UC sleep commands %llu",
         (unsigned long long)sccu_n_refen, (unsigned long long)sccu_n_slpen, (unsigned long long)sccu_max_tdmini,
         (unsigned long long)sccu_n_ucslp);
}

static uint32_t sccu_nqtz(void) { uint32_t n = sccu.nqtz & SCCU_NQTZ_NQTZ; return n ? n : 1; }
static void sccu_freq(void) { sccu.timer_freq = FRTC_HZ / sccu_nqtz(); }
static uint64_t sccu_counter(bool real)
{
    uint64_t n = sccu.timer_cnt;
    if (sccu.enabled) n += (host_now_ns() - sccu.start) * sccu.timer_freq / 1000000000ull;
    return real ? n : (n < sccu.tdmini ? n : sccu.tdmini);
}
static uint64_t sccu_ticks_ns(uint64_t t) { return t * 1000000000ull / sccu.timer_freq + (t ? 1 : 0); }
static void sccu_active(void)
{
    sccu.sccuclksta = SCCU_SCCUCLKSTA_CPUCLK | SCCU_SCCUCLKSTA_GSMCLK;
    sccu.sccumsta = SCCU_SCCUMSTA_UC_ON | SCCU_SCCUMSTA_TCXO_ON | SCCU_SCCUMSTA_SHAP_ON;
}
static void sccu_timer_cb(void *o)
{
    if (!sccu.enabled) return;
    uint32_t overflow = sccu.tdmini + 1;
    uint64_t c = sccu_counter(true);
    if (c >= sccu.tdmini && !sccu.irq_fired) { sccu.irq_fired = true; pmod_src_trigger(&sccu.src[1]); }
    if (c >= overflow) {
        sccu.start = 0;
        sccu.timer_cnt = sccu.tdmini;
        sccu.enabled = false;
        sccu.slpctrl &= ~SCCU_SLPCTRL_SLPEN;
        sccu_active();
    } else htimer_mod(sccu.timer, sccu.start + sccu_ticks_ns(overflow));
}
static void sccu_start_sleep(void)
{
    sccu_freq();
    sccu.timer_cnt = 0;
    sccu.start = host_now_ns();
    sccu.enabled = true;
    sccu.irq_fired = false;
    sccu.slpctrl |= SCCU_SLPCTRL_SLPEN;
    sccu.sccuclksta &= ~SCCU_SCCUCLKSTA_GSMCLK;
    htimer_mod(sccu.timer, sccu.start + sccu_ticks_ns(sccu.tdmini ? sccu.tdmini : 1));
    LOGD("sccu", "sleep timer %u ticks (%llu us)", sccu.tdmini + 1, (unsigned long long)sccu_ticks_ns(sccu.tdmini + 1) / 1000);
}
static void sccu_calibrate(void)
{
    uint32_t rmc = pmod_clc_rmc(&sccu.clc);
    uint32_t f = XTAL_HZ / (rmc ? rmc : 1);
    uint64_t standby = (uint64_t)sccu_nqtz() * 16 * f / FRTC_HZ;
    uint32_t refout = standby < 960000 ? 960000 - (uint32_t)standby : 0;
    sccu.ref = ((refout << SCCU_REF_REFOUT_SHIFT) & SCCU_REF_REFOUT) | ((128u << SCCU_REF_REFPOS_SHIFT) & SCCU_REF_REFPOS);
    sccu.slpctrl &= ~(SCCU_SLPCTRL_REFEN | SCCU_SLPCTRL_REFERR);
    if (refout <= 16 || refout > (SCCU_REF_REFOUT >> SCCU_REF_REFOUT_SHIFT)) sccu.slpctrl |= SCCU_SLPCTRL_REFERR;
    if (log_once(0x5CC0CA1000000000ull | (sccu.slpctrl & SCCU_SLPCTRL_REFERR)))
        LOGI("sccu", "calibration: rmc %u nqtz %u -> %llu cycles, refout %u%s (pc=%08x)", rmc, sccu_nqtz(),
             (unsigned long long)standby, refout, (sccu.slpctrl & SCCU_SLPCTRL_REFERR) ? " REFERR" : "", bus_cur_pc);
}

static uint32_t sccu_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v;
    switch (a) {
    case 0x00: v = pmod_clc_get(&sccu.clc); break;
    case 0x08: v = 0x00000002; break;
    case SCCU_SPCR: v = sccu.spcr; break;
    case SCCU_TDMINI: v = sccu.tdmini; break;
    case SCCU_TDMOUT: v = (uint32_t)sccu_counter(false); break;
    case SCCU_SLPCTRL: v = sccu.slpctrl; break;
    case SCCU_REFIN: v = sccu.refin; break;
    case SCCU_REF: v = sccu.ref; break;
    case SCCU_NQTZ: v = sccu.nqtz; break;
    case SCCU_SCCTRL: v = sccu.scctrl; break;
    case SCCU_WAIT: v = sccu.wait; break;
    case SCCU_HWWAKEUP: v = sccu.hwwakeup; break;
    case SCCU_SCCUCLKSTA: v = sccu.sccuclksta; break;
    case SCCU_SCCUMSTA: v = sccu.sccumsta; break;
    case SCCU_UNK_SRC: v = pmod_src_get(&sccu.src[0]); break;
    case SCCU_WAKE_SRC: v = pmod_src_get(&sccu.src[1]); break;
    default: v = sccu.junk[a / 4]; unk_access("sccu", PMB8876_SCCU_BASE + off, false, 0, size); break;
    }
    return pmod_rd_sub(v, off, size);
}

static void sccu_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (size != 4) val = pmod_wr_sub(sccu_read(o, a, 4), off, val, size);
    switch (a) {
    case 0x00: pmod_clc_set(&sccu.clc, val); sccu_freq(); break;
    case SCCU_SPCR: sccu.spcr = val & (SCCU_SPCR_DPDN | SCCU_SPCR_APDN | SCCU_SPCR_DROFF | SCCU_SPCR_DREN); break;
    case SCCU_TDMINI: sccu.tdmini = val & SCCU_TDMINI_TDMAIN; break;
    case SCCU_SLPCTRL: {
        uint32_t st = sccu.slpctrl & (SCCU_SLPCTRL_REFEN | SCCU_SLPCTRL_SLPEN | SCCU_SLPCTRL_REFERR);
        sccu.slpctrl = st | (val & (SCCU_SLPCTRL_SLPRST | SCCU_SLPCTRL_HWACTDI));
        if (val & SCCU_SLPCTRL_SLPRST) {
            htimer_stop(sccu.timer);
            sccu.enabled = false; sccu.start = 0; sccu.timer_cnt = 0; sccu.irq_fired = false;
            sccu.slpctrl &= ~SCCU_SLPCTRL_SLPEN;
            sccu_active();
        }
        if ((val & SCCU_SLPCTRL_REFEN) && !(st & SCCU_SLPCTRL_REFEN)) { sccu_n_refen++; sccu_calibrate(); }   /* emu: after ~37 ms */
        if ((val & SCCU_SLPCTRL_SLPEN) && !sccu.enabled) {
            sccu_n_slpen++;
            if (sccu.tdmini > sccu_max_tdmini) sccu_max_tdmini = sccu.tdmini;
            sccu_start_sleep();
        }
        if (val & SCCU_SLPCTRL_SLPSTP) {
            sccu.timer_cnt = (uint32_t)sccu_counter(false);
            sccu.start = 0;
            sccu.enabled = false;
            sccu.slpctrl &= ~(SCCU_SLPCTRL_SLPEN | SCCU_SLPCTRL_SLPSTP);
            htimer_stop(sccu.timer);
            sccu_active();
        }
        break;
    }
    case SCCU_REFIN: sccu.refin = val & SCCU_REFIN_REFIN; break;
    case SCCU_NQTZ: sccu.nqtz = val & SCCU_NQTZ_NQTZ; sccu_freq(); break;
    case SCCU_SCCTRL: {
        uint32_t cmd = val & (SCCU_SCCTRL_UCSLP | SCCU_SCCTRL_UCWUP | SCCU_SCCTRL_SSCRST);
        /* emu completes after 3 RTC cycles (~92 us); here at once: register reads back 0 */
        if (cmd & (SCCU_SCCTRL_UCWUP | SCCU_SCCTRL_SSCRST)) sccu_active();
        else if (cmd & SCCU_SCCTRL_UCSLP) {
            sccu_n_ucslp++;
            sccu.sccuclksta &= ~(SCCU_SCCUCLKSTA_CPUCLK | SCCU_SCCUCLKSTA_GSMCLK);
            sccu.sccumsta = SCCU_SCCUMSTA_TCXO_OFF;
        }
        sccu.scctrl = 0;
        break;
    }
    case SCCU_WAIT: sccu.wait = val & (SCCU_WAIT_PREWUP | SCCU_WAIT_WAIT); break;
    case SCCU_HWWAKEUP:
        sccu.hwwakeup = val & (SCCU_HWWAKEUP_RTC_EN | SCCU_HWWAKEUP_KPD_EN | SCCU_HWWAKEUP_SIM_EN | SCCU_HWWAKEUP_EXT_EN);
        break;
    case SCCU_UNK_SRC: pmod_src_set(&sccu.src[0], val); break;
    case SCCU_WAKE_SRC: pmod_src_set(&sccu.src[1], val); break;
    default: sccu.junk[a / 4] = val; unk_access("sccu", PMB8876_SCCU_BASE + off, true, val, size); break;
    }
}
static const mmio_ops_t sccu_ops = { sccu_read, sccu_write };

static void sccu_reset(void)
{
    htimer_t *t = sccu.timer;
    memset(&sccu, 0, sizeof sccu);
    sccu.timer = t ? t : htimer_new("sccu-sleep", sccu_timer_cb, NULL);
    htimer_stop(sccu.timer);
    pmod_clc_init(&sccu.clc);
    pmod_src_init(&sccu.src[0], PMB8876_SCCU_UNK_IRQ);
    pmod_src_init(&sccu.src[1], PMB8876_SCCU_WAKE_IRQ);
    sccu.nqtz = 0x97;
    sccu.wait = 3u << SCCU_WAIT_PREWUP_SHIFT;
    sccu_freq();
    sccu_active();
}

/* ======================================================================== SCU */
static struct {
    pmod_src_t exti[8], service[5], unk[3];   /* service: 0 = PM_INT (56), 1..4 = DSP0..3 (57..60) */
    uint32_t exti_edge, exti_filter, exti_level;
    uint32_t wdtcon0, wdtcon1, wdt_status;
    uint16_t wdt_counter;
    uint32_t rst_status, rst_con, rst_req, romamcr, ebuclc, ebuclc1, ebuclc2, rtcif, boot_flag, dmars, dsp_int, sleep_req;
    uint32_t junk[SCU_IO_SIZE / 4];
} scu;

void (*scu_dsp_int_hook)(uint32_t);
void (*scu_rst_req_hook)(uint32_t);

static const uint16_t exti_src_off[8] = { SCU_EXTI0_SRC, SCU_EXTI1_SRC, SCU_EXTI2_SRC, SCU_EXTI3_SRC,
                                          SCU_EXTI4_SRC, SCU_EXTI5_SRC, SCU_EXTI6_SRC, SCU_EXTI7_SRC };
static pmod_src_t *scu_src_at(uint32_t a)
{
    for (int i = 0; i < 8; i++) if (a == exti_src_off[i]) return &scu.exti[i];
    switch (a) {
    case SCU_PM_INT_SRC: return &scu.service[0];
    case SCU_DSP_SRC0: return &scu.service[1];
    case SCU_DSP_SRC1: return &scu.service[2];
    case SCU_DSP_SRC2: return &scu.service[3];
    case SCU_DSP_SRC3: return &scu.service[4];
    case SCU_UNK0_SRC: return &scu.unk[0];
    case SCU_UNK1_SRC: return &scu.unk[1];
    case SCU_UNK2_SRC: return &scu.unk[2];
    }
    return NULL;
}

void scu_exti_input(unsigned n, int level)
{
    if (n >= 8) return;
    uint32_t bit = 1u << n;
    bool old = scu.exti_level & bit, lv = level != 0;
    if (old == lv) return;
    if (lv) scu.exti_level |= bit; else scu.exti_level &= ~bit;
    uint32_t edge = (scu.exti_edge >> (2 * n)) & 3;      /* bit0 rising, bit1 falling */
    bool fire = lv ? (edge & 1) : (edge & 2);
    LOGD("scu", "EXTI%u -> %d (edge cfg %u)%s", n, lv, edge, fire ? " -> SRC" : "");
    if (fire) pmod_src_trigger(&scu.exti[n]);
}

void scu_exti_set_level(unsigned n, int level)
{
    if (n >= 8) return;
    if (level) scu.exti_level |= 1u << n; else scu.exti_level &= ~(1u << n);
}

void scu_dsp_irq(unsigned n) { if (n < 4) pmod_src_trigger(&scu.service[1 + n]); }
uint32_t scu_get_dmars(void) { return scu.dmars; }

/* watchdog: state machine as in emu scu.c, but the counter never runs and nothing ever resets */
static void wdt_requested_mode(void)
{
    scu.wdt_status = 0;
    if (scu.wdtcon1 & SCU_WDTCON1_WDTIR) scu.wdt_status |= SCU_WDT_SR_WDTIS;
    if (scu.wdtcon1 & SCU_WDTCON1_WDTDR) scu.wdt_status |= SCU_WDT_SR_WDTDS;
    else scu.wdt_counter = (scu.wdtcon0 & SCU_WDTCON0_WDTREL) >> SCU_WDTCON0_WDTREL_SHIFT;
}
static void wdt_prewarning(uint32_t err)
{
    scu.wdt_status = (scu.wdt_status | err | SCU_WDT_SR_WDTPR) & ~SCU_WDT_SR_WDTDS;
    scu.wdt_counter = 0xFFFC;
    if (log_once(0x5C0000000ull | err)) LOGW("scu", "watchdog access error %x pc=%08x (WDT ignored)", err, bus_cur_pc);
}
static bool wdt_pw_valid(uint32_t v)
{
    uint32_t cfg = SCU_WDTCON0_ENDINIT | SCU_WDTCON0_WDTPW | SCU_WDTCON0_WDTREL;
    return v == ((scu.wdtcon0 & cfg) | SCU_WDTCON0_WDTHPW1 | (scu.wdtcon1 & (SCU_WDTCON1_WDTIR | SCU_WDTCON1_WDTDR)));
}
static bool wdt_modify_valid(uint32_t v)
{
    uint32_t g = SCU_WDTCON0_WDTLCK | SCU_WDTCON0_WDTHPW0 | SCU_WDTCON0_WDTHPW1;
    return (v & g) == (SCU_WDTCON0_WDTLCK | SCU_WDTCON0_WDTHPW1);
}
static void wdt_write_con0(uint32_t v)
{
    if (scu.wdt_status & SCU_WDT_SR_WDTPR) {
        if (!wdt_pw_valid(v) && !wdt_modify_valid(v)) scu.wdt_status |= SCU_WDT_SR_WDTAE;
        return;
    }
    if (scu.wdtcon0 & SCU_WDTCON0_WDTLCK) {
        if (!wdt_pw_valid(v)) { wdt_prewarning(SCU_WDT_SR_WDTAE); return; }
        scu.wdtcon0 &= ~SCU_WDTCON0_WDTLCK;
        if (!(scu.wdt_status & SCU_WDT_SR_WDTTO)) {
            scu.wdt_counter = 0xFFFC;
            scu.wdt_status = (scu.wdt_status & SCU_WDT_SR_WDTIS) | SCU_WDT_SR_WDTTO;
        }
        return;
    }
    if (!wdt_modify_valid(v)) { wdt_prewarning(SCU_WDT_SR_WDTAE); return; }
    scu.wdtcon0 = (v & (SCU_WDTCON0_ENDINIT | SCU_WDTCON0_WDTPW | SCU_WDTCON0_WDTREL)) | SCU_WDTCON0_WDTLCK;
    if (scu.wdtcon0 & SCU_WDTCON0_ENDINIT) wdt_requested_mode();
}

static uint32_t scu_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v;
    pmod_src_t *s;
    switch (a) {
    case SCU_CLC: v = pmod_clc_get(&sccu.clc); break;        /* shared with SCCU, as in emu */
    case SCU_ID: v = 0xF040C012; break;
    case SCU_MANID: v = 0x1823; break;
    case SCU_CHIPID: v = 0x1B00 | 0x10; break;               /* PMB8876 rev 0x10 (board cpu.rev) */
    case SCU_RST_REQ: v = scu.rst_req; break;
    case SCU_RST_SR: v = scu.rst_status; break;
    case SCU_RST_CON: v = scu.rst_con; break;
    case SCU_WDT_SR: v = scu.wdt_status | ((uint32_t)scu.wdt_counter << SCU_WDT_SR_WDTTIM_SHIFT); break;
    case SCU_WDTCON0: v = scu.wdtcon0; break;
    case SCU_WDTCON1: v = scu.wdtcon1; break;
    case SCU_EBUCLC: v = scu.ebuclc; break;
    case SCU_EBUCLC1: v = scu.ebuclc1 | SCU_EBUCLC1_READY; break;
    case SCU_EBUCLC2: v = scu.ebuclc2 | SCU_EBUCLC2_READY; break;
    case SCU_RTCIF: v = scu.rtcif; break;
    case SCU_ROMAMCR: v = scu.romamcr; break;
    case SCU_BOOT_FLAG: v = scu.boot_flag; break;
    case SCU_RTID: v = 0; break;
    case SCU_DMARS: v = scu.dmars; break;
    case SCU_UID0: case SCU_UID1: case SCU_UID2: v = 0; break;
    case SCU_EXTI_FILTER: v = scu.exti_filter; break;
    case SCU_EXTI_EDGE: v = scu.exti_edge; break;
    case SCU_DSP_INT: v = scu.dsp_int; break;
    case SCU_SLEEP_REQ: v = scu.sleep_req; break;
    case SCU_EMU_ID: v = 0; break;
    default:
        if ((s = scu_src_at(a))) { v = pmod_src_get(s); break; }
        v = scu.junk[a / 4];
        unk_access("scu", PMB8876_SCU_BASE + off, false, 0, size);
        break;
    }
    return pmod_rd_sub(v, off, size);
}

static void scu_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    pmod_src_t *s;
    if (size != 4) val = pmod_wr_sub(scu_read(o, a, 4), off, val, size);
    switch (a) {
    case SCU_CLC: pmod_clc_set(&sccu.clc, val); sccu_freq(); break;
    case SCU_RST_CON:
        if (scu.wdtcon0 & SCU_WDTCON0_ENDINIT) break;
        scu.rst_con = val & (SCU_RST_CON_SWCFG | SCU_RST_CON_SWBRKIN | SCU_RST_CON_SWBOOT);
        LOGW("scu", "software reset requested (RST_CON <- %08x) pc=%08x -> exit %d", val, bus_cur_pc, EXIT_GUEST_RESET);
        runner_exit(EXIT_GUEST_RESET);
    case SCU_RST_REQ:
        if (val != scu.rst_req) LOGD("scu", "RST_REQ <- %08x pc=%08x", val, bus_cur_pc);
        scu.rst_req = val;
        if (scu_rst_req_hook) scu_rst_req_hook(val);
        break;
    case SCU_WDTCON0: wdt_write_con0(val); break;
    case SCU_WDTCON1:
        if (!(scu.wdtcon0 & SCU_WDTCON0_ENDINIT) && !(scu.wdt_status & SCU_WDT_SR_WDTPR))
            scu.wdtcon1 = val & (SCU_WDTCON1_WDTIR | SCU_WDTCON1_WDTDR);
        break;
    case SCU_EBUCLC: scu.ebuclc = val; break;
    case SCU_EBUCLC1: scu.ebuclc1 = val; break;
    case SCU_EBUCLC2: scu.ebuclc2 = val; break;
    case SCU_RTCIF: scu.rtcif = val; break;
    case SCU_ROMAMCR:
        if ((val ^ scu.romamcr) & SCU_ROMAMCR_MOUNT_BROM)
            LOGD("scu", "ROMAMCR <- %08x (BROM mirror at 0 %s; ITCM is host-shadowed anyway)", val,
                 val & SCU_ROMAMCR_MOUNT_BROM ? "on" : "off");
        scu.romamcr = val;
        break;
    case SCU_BOOT_FLAG: scu.boot_flag = val; break;
    case SCU_DMARS: scu.dmars = val; break;
    case SCU_EXTI_FILTER: scu.exti_filter = val & 0x3FFFF; break;
    case SCU_EXTI_EDGE:
        scu.exti_edge = val & 0x3FFFF;
        LOGD("scu", "EXTI_EDGE <- %05x pc=%08x", scu.exti_edge, bus_cur_pc);
        break;
    case SCU_DSP_INT:
        scu.dsp_int = val & SCU_DSP_INT_REQ;
        if (scu_dsp_int_hook) scu_dsp_int_hook(scu.dsp_int);
        break;
    case SCU_SLEEP_REQ: scu.sleep_req = val & SCU_SLEEP_REQ_REQ; break;
    default:
        if ((s = scu_src_at(a))) { pmod_src_set(s, val); break; }
        scu.junk[a / 4] = val;
        unk_access("scu", PMB8876_SCU_BASE + off, true, val, size);
        break;
    }
}
static const mmio_ops_t scu_ops = { scu_read, scu_write };

static void scu_reset(void)
{
    memset(&scu, 0, sizeof scu);
    for (int i = 0; i < 8; i++) pmod_src_init(&scu.exti[i], PMB8876_SCU_EXTI0_IRQ + i);
    pmod_src_init(&scu.service[0], PMB8876_SCU_PM_INT_IRQ);
    for (int i = 0; i < 4; i++) pmod_src_init(&scu.service[1 + i], PMB8876_SCU_DSP0_IRQ + i);
    pmod_src_init(&scu.unk[0], PMB8876_SCU_UNK0_IRQ);
    pmod_src_init(&scu.unk[1], PMB8876_SCU_UNK1_IRQ);
    pmod_src_init(&scu.unk[2], PMB8876_SCU_UNK2_IRQ);
    scu.wdtcon0 = SCU_WDTCON0_WDTLCK | (0xFFFCu << SCU_WDTCON0_WDTREL_SHIFT);
    scu.wdt_counter = 0xFFFC;
    scu.wdt_status = SCU_WDT_SR_WDTDS | SCU_WDT_SR_WDTTO;
    scu.rst_status = SCU_RST_SR_RSSTM | SCU_RST_SR_RSEXT | SCU_RST_SR_PWDRST;   /* power-on reset */
    scu.romamcr = SCU_ROMAMCR_MOUNT_BROM;
}

/* ======================================================================== EBU */
static struct {
    pmod_clc_t clc;
    uint32_t con, bfcon, emuovl, usercon;
    uint32_t addrsel[8], buscon[8], busap[8], sdrmcon[2], sdrmref[2], sdrmod[2];
    uint32_t junk[EBU_IO_SIZE / 4 + 1];
} ebu;

static uint32_t *ebu_reg(uint32_t a, bool *known)
{
    *known = true;
    if (a >= EBU_ADDRSEL0 && a <= EBU_ADDRSEL6 && !(a & 7)) return &ebu.addrsel[(a - EBU_ADDRSEL0) / 8];
    if (a >= EBU_BUSCON0 && a <= EBU_BUSCON6 && !(a & 7)) return &ebu.buscon[(a - EBU_BUSCON0) / 8];
    if (a >= EBU_BUSAP0 && a <= EBU_BUSAP6 && !(a & 7)) return &ebu.busap[(a - EBU_BUSAP0) / 8];
    switch (a) {
    case EBU_CON: return &ebu.con;
    case EBU_BFCON: return &ebu.bfcon;
    case EBU_EMUOVL: return &ebu.emuovl;
    case EBU_USERCON: return &ebu.usercon;
    case EBU_EMUAS: return &ebu.addrsel[7];
    case EBU_EMUBC: return &ebu.buscon[7];
    case EBU_EMUBAP: return &ebu.busap[7];
    case EBU_SDRMCON0: case EBU_SDRMCON1: return &ebu.sdrmcon[(a - EBU_SDRMCON0) / 8];
    case EBU_SDRMREF0: case EBU_SDRMREF1: return &ebu.sdrmref[(a - EBU_SDRMREF0) / 8];
    case EBU_SDRMOD0: case EBU_SDRMOD1: return &ebu.sdrmod[(a - EBU_SDRMOD0) / 8];
    }
    *known = false;
    return &ebu.junk[a / 4];
}

static uint32_t ebu_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v;
    bool known;
    switch (a) {
    case EBU_CLC: v = pmod_clc_get(&ebu.clc); break;
    case EBU_ID: v = 0x0014C005; break;
    case EBU_SDRSTAT0: case EBU_SDRSTAT1: v = EBU_SDRSTAT_UNK8; break;       /* never busy */
    case EBU_SDRMREF0: case EBU_SDRMREF1:
        v = ebu.sdrmref[(a - EBU_SDRMREF0) / 8] | EBU_SDRMREF_SELFRENST | EBU_SDRMREF_SELFREXST;
        break;
    default:
        v = *ebu_reg(a, &known);
        if (!known) unk_access("ebu", PMB8876_EBU_BASE + off, false, 0, size);
        break;
    }
    return pmod_rd_sub(v, off, size);
}

static void ebu_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    bool known;
    if (a == EBU_CLC) { pmod_clc_set(&ebu.clc, pmod_wr_sub(pmod_clc_get(&ebu.clc), off, val, size)); return; }
    uint32_t *p = ebu_reg(a, &known);
    uint32_t nv = pmod_wr_sub(*p, off, val, size);
    if (!known) unk_access("ebu", PMB8876_EBU_BASE + off, true, val, size);
    else if (nv != *p && ((a >= EBU_ADDRSEL0 && a <= EBU_ADDRSEL6) || a == EBU_EMUAS)) {
        uint32_t base = nv & EBU_ADDRSEL_BASE, mask = (nv & EBU_ADDRSEL_MASK) >> EBU_ADDRSEL_MASK_SHIFT;
        LOGI("ebu", "ADDRSEL%u <- %08x: %s %08x size %x pc=%08x", a == EBU_EMUAS ? 7 : (a - EBU_ADDRSEL0) / 8, nv,
             nv & EBU_ADDRSEL_REGENAB ? "on" : "off", base, 1u << (27 - mask), bus_cur_pc);
    }
    *p = nv;
}
static const mmio_ops_t ebu_ops = { ebu_read, ebu_write };

static void ebu_reset(void) { memset(&ebu, 0, sizeof ebu); pmod_clc_init(&ebu.clc); }

/* ======================================================================== registration */
static void sys_reset(void) { cgu_reset(); sccu_reset(); scu_reset(); ebu_reset(); }

static int sys_init(void)
{
    sys_reset();
    if (mmio_map(PMB8876_EBU_BASE, 0x200, &ebu_ops, NULL, "ebu")) return -1;
    if (mmio_map(PMB8876_SCU_BASE, SCU_IO_SIZE, &scu_ops, NULL, "scu")) return -1;
    if (mmio_map(PMB8876_CGU_BASE, CGU_IO_SIZE, &cgu_ops, NULL, "cgu")) return -1;
    if (mmio_map(PMB8876_SCCU_BASE, SCCU_IO_SIZE, &sccu_ops, NULL, "sccu")) return -1;
    at_exit_hook(sccu_stats);
    return 0;
}

EL71_DEVICE(scu, .init = sys_init, .reset = sys_reset, .prio = 20);
