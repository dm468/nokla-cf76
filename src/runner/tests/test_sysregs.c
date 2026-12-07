/* tests/test_sysregs.c — M1-T6a unit tests: EBU/SCU/CGU/SCCU, GPIO, ADC, I2C v2 + PMIC, misc register files,
 * empty windows.  Driven through bus_read/bus_write (the same path the SIGSEGV decoder uses).
 * Run: make test TESTS=sysregs */
#define _GNU_SOURCE
#include <time.h>
#include "test.h"
#include "decode.h"
#include "irq.h"
#include "timers.h"
#include "cpu_regs.h"
#include "sysregs.h"

static uint32_t R(uint32_t a) { uint32_t v = 0xDEADBEEF; CHECK(bus_read(a, 4, &v)); return v; }
static void W(uint32_t a, uint32_t v) { CHECK(bus_write(a, 4, v)); }

#define CGU  PMB8876_CGU_BASE
#define SCU  PMB8876_SCU_BASE
#define SCCU PMB8876_SCCU_BASE
#define GPIO PMB8876_GPIO_BASE
#define ADC  PMB8876_ADC_BASE
#define I2C  PMB8876_I2C_BASE

TEST(sysregs_cgu)
{
    CHECK(R(CGU + CGU_STAT) & CGU_STAT_LOCK);
    W(CGU + CGU_SRC, MOD_SRC_SRE);
    /* power the PLL down -> unlocked, then up with new dividers -> locked on the very next read, IRQ 65 */
    W(CGU + CGU_OSC, 0x01070000);
    CHECK(!(R(CGU + CGU_STAT) & CGU_STAT_LOCK));
    W(CGU + CGU_OSC, 0x01070001);
    int polls = 0;
    while (!(R(CGU + CGU_STAT) & CGU_STAT_LOCK) && polls < 100000) polls++;
    CHECK_EQ(polls, 0);
    CHECK_EQ(irq_level(PMB8876_CGU_IRQ), 1);
    CHECK(R(CGU + CGU_SRC) & MOD_SRC_SRR);
    W(CGU + CGU_SRC, MOD_SRC_SRE | MOD_SRC_CLRR);
    CHECK_EQ(irq_level(PMB8876_CGU_IRQ), 0);
    W(CGU + CGU_SRC, 0);
    /* fSYS = fPLL/2 = 26 MHz * 8 / 2 / 2 = 52 MHz; AHB = PLL = 104 MHz */
    W(CGU + CGU_CON1, CGU_CON1_FSYS_CLKSEL_PLL | CGU_CON1_AHB_CLKSEL_PLL);
    CHECK_EQ(cgu_fsys(), 52000000);
    CHECK_EQ(cgu_fahb(), 104000000);
    CHECK_EQ(cgu_fcpu(), 104000000);
    CHECK_EQ(R(CGU + CGU_CON1), CGU_CON1_FSYS_CLKSEL_PLL | CGU_CON1_AHB_CLKSEL_PLL);
}

TEST(sysregs_scu)
{
    CHECK_EQ(R(SCU + SCU_ID), 0xF040C012);
    CHECK_EQ(R(SCU + SCU_CHIPID), 0x1B10);
    CHECK_EQ(R(SCU + SCU_MANID), 0x1823);
    CHECK(R(SCU + SCU_RST_SR) & SCU_RST_SR_PWDRST);
    CHECK_EQ(R(SCU + SCU_EBUCLC1) & SCU_EBUCLC1_READY, SCU_EBUCLC1_READY);
    W(SCU + SCU_EBUCLC, 0x100);                          /* first boot write (A0090008) */
    CHECK_EQ(R(SCU + SCU_EBUCLC), 0x100);
    /* watchdog: unlock with the password, then modify with ENDINIT: no access error, never fires */
    uint32_t c0 = R(SCU + SCU_WDTCON0);
    CHECK(c0 & SCU_WDTCON0_WDTLCK);
    W(SCU + SCU_WDTCON0, (c0 & (SCU_WDTCON0_ENDINIT | SCU_WDTCON0_WDTPW | SCU_WDTCON0_WDTREL)) | SCU_WDTCON0_WDTHPW1);
    CHECK(!(R(SCU + SCU_WDTCON0) & SCU_WDTCON0_WDTLCK));
    W(SCU + SCU_WDTCON0, (c0 & SCU_WDTCON0_WDTREL) | SCU_WDTCON0_WDTLCK | SCU_WDTCON0_WDTHPW1 | SCU_WDTCON0_ENDINIT);
    CHECK(!(R(SCU + SCU_WDT_SR) & SCU_WDT_SR_WDTAE));
    CHECK(R(SCU + SCU_WDTCON0) & SCU_WDTCON0_ENDINIT);
    /* DSP -> ARM request: SRC0 enabled -> line 57 */
    W(SCU + SCU_DSP_SRC0, MOD_SRC_SRE | 3);
    scu_dsp_irq(0);
    CHECK_EQ(irq_level(PMB8876_SCU_DSP0_IRQ), 1);
    W(SCU + SCU_DSP_SRC0, MOD_SRC_SRE | MOD_SRC_CLRR);
    CHECK_EQ(irq_level(PMB8876_SCU_DSP0_IRQ), 0);
    /* byte write into a SRC keeps the other bytes */
    CHECK(bus_write(SCU + SCU_DSP_SRC0, 1, 7));
    CHECK_EQ(R(SCU + SCU_DSP_SRC0), MOD_SRC_SRE | 7);
    W(SCU + SCU_DSP_SRC0, 0);
}

TEST(sysregs_gpio_exti)
{
    CHECK_EQ(R(GPIO + GPIO_ID), 0xF023C032);
    /* board inputs: HWID 407 = TYPE1..4 0,0,0,1; slider open; no cable (AC_RX 0); no card */
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 68) & GPIO_DATA, 0);
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 67) & GPIO_DATA, 0);
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 66) & GPIO_DATA, 0);
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 69) & GPIO_DATA, GPIO_DATA_HIGH);
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 39) & GPIO_DATA, 0);                /* slider open: SW2 0, SW1 1 */
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 99) & GPIO_DATA, GPIO_DATA_HIGH);
    CHECK_EQ(gpio_slider_closed(), 0);
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 11) & GPIO_DATA, 0);                /* no data cable (dev/cable.c plugs it) */
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 77) & GPIO_DATA, 0);
    /* slider pin 39 as EXTI1 (IS = 3 = ALT2, as the EL71 firmware sets it), any edge, SRC enabled -> IRQ 49 */
    W(SCU + SCU_EXTI_EDGE, SCU_EXTI_EDGE_EXT1_ANY);
    W(SCU + SCU_EXTI1_SRC, MOD_SRC_SRE | 1);
    gpio_set_input(GPIO_PIN_OPEN_CLOSE_SW2, 1);                 /* not muxed yet: no edge */
    W(GPIO + GPIO_PIN0 + 4 * 39, GPIO_PS_ALT | (3u << GPIO_IS_SHIFT));
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI1_IRQ), 0);
    gpio_set_input(GPIO_PIN_OPEN_CLOSE_SW2, 0);
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI1_IRQ), 1);
    CHECK_EQ(R(GPIO + GPIO_PIN0 + 4 * 39) & GPIO_DATA, 0);    /* alt input, no alt output: reads the pin */
    W(SCU + SCU_EXTI1_SRC, MOD_SRC_SRE | MOD_SRC_CLRR | 1);
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI1_IRQ), 0);
    W(SCU + SCU_EXTI_EDGE, SCU_EXTI_EDGE_EXT1_RISING);
    gpio_set_input(GPIO_PIN_OPEN_CLOSE_SW2, 0);                 /* no change */
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI1_IRQ), 0);
    gpio_set_input(GPIO_PIN_OPEN_CLOSE_SW2, 1);
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI1_IRQ), 1);
    W(SCU + SCU_EXTI1_SRC, MOD_SRC_CLRR);
    W(SCU + SCU_EXTI_EDGE, 0);
    /* slider = 2 hall sensors: SW1 pin 99 IS = ALT2 -> EXTI7; open <-> closed passes "both 1" and edges both */
    gpio_slider_set(1);
    CHECK_EQ(gpio_slider_closed(), 0);
    W(SCU + SCU_EXTI_EDGE, SCU_EXTI_EDGE_EXT1_ANY | SCU_EXTI_EDGE_EXT7_ANY);
    W(SCU + SCU_EXTI7_SRC, MOD_SRC_SRE | 1);
    W(SCU + SCU_EXTI1_SRC, MOD_SRC_SRE | 1);
    W(GPIO + GPIO_PIN0 + 4 * 99, GPIO_PS_ALT | (3u << GPIO_IS_SHIFT));
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI7_IRQ), 0);
    gpio_slider_set(0);                                          /* close: SW2 -> 1, then SW1 -> 0 */
    CHECK_EQ(gpio_slider_closed(), 1);
    CHECK_EQ(gpio_get_input(GPIO_PIN_OPEN_CLOSE_SW1), 0);
    CHECK_EQ(gpio_get_input(GPIO_PIN_OPEN_CLOSE_SW2), 1);
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI7_IRQ), 1);
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI1_IRQ), 1);
    W(SCU + SCU_EXTI7_SRC, MOD_SRC_SRE | MOD_SRC_CLRR | 1);
    W(SCU + SCU_EXTI1_SRC, MOD_SRC_SRE | MOD_SRC_CLRR | 1);
    gpio_slider_set(1);                                          /* open: SW1 -> 1, then SW2 -> 0 */
    CHECK_EQ(gpio_slider_closed(), 0);
    CHECK_EQ(gpio_get_input(GPIO_PIN_OPEN_CLOSE_SW1), 1);
    CHECK_EQ(gpio_get_input(GPIO_PIN_OPEN_CLOSE_SW2), 0);
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI7_IRQ), 1);
    CHECK_EQ(irq_level(PMB8876_SCU_EXTI1_IRQ), 1);
    W(SCU + SCU_EXTI7_SRC, MOD_SRC_CLRR);
    W(SCU + SCU_EXTI1_SRC, MOD_SRC_CLRR);
    W(SCU + SCU_EXTI_EDGE, 0);
    W(GPIO + GPIO_PIN0 + 4 * 99, GPIO_PS_MANUAL | GPIO_DIR_IN);
    W(GPIO + GPIO_PIN0 + 4 * 39, GPIO_PS_MANUAL | GPIO_DIR_IN);
    /* outputs: manual + out + high -> gpio_get_output */
    W(GPIO + GPIO_PIN0 + 4 * 43, GPIO_PS_MANUAL | GPIO_DIR_OUT | GPIO_DATA_HIGH);
    CHECK_EQ(gpio_get_output(43), 1);
    W(GPIO + GPIO_PIN0 + 4 * 43, GPIO_PS_MANUAL | GPIO_DIR_OUT);
    CHECK_EQ(gpio_get_output(43), 0);
    W(GPIO + GPIO_PIN0 + 4 * 43, GPIO_PS_MANUAL | GPIO_DIR_IN);
    CHECK_EQ(gpio_get_output(43), -1);
}

TEST(sysregs_adc)
{
    CHECK_EQ(R(ADC + ADC_ID), 0xF024C021);
    W(ADC + ADC_SRC0, MOD_SRC_SRE);
    /* battery: M1 divider 3700 mV * 220k/550k = 1480 mV, gain 0.44 -> 652 mV -> (652+1000)*4095/2000 = 0xD37 */
    W(ADC + ADC_CTRL, ADC_CTRL_ADCON | ADC_CTRL_START | ADC_CTRL_ENSTOP | ADC_CTRL_MX_M1);
    CHECK(R(ADC + ADC_STAT) & ADC_STAT_READY);
    CHECK_EQ(irq_level(PMB8876_ADC_INT0_IRQ), 1);
    CHECK_EQ(R(ADC + ADC_DATA0), 0xD37);
    CHECK(!(R(ADC + ADC_STAT) & ADC_STAT_READY));
    CHECK(!(R(ADC + ADC_CTRL) & ADC_CTRL_START));
    W(ADC + ADC_SRC0, MOD_SRC_SRE | MOD_SRC_CLRR);
    CHECK_EQ(irq_level(PMB8876_ADC_INT0_IRQ), 0);
    /* M0 with 60 uA through 9300 Ohm = 558 mV, gain 0.5 -> 279 mV -> (1279*4095+1999)/2000 = 0xA3B */
    W(ADC + ADC_CTRL, ADC_CTRL_ADCON | ADC_CTRL_START | ADC_CTRL_ENSTOP | ADC_CTRL_MX_M0 | ADC_CTRL_TC_I_60);
    CHECK_EQ(R(ADC + ADC_DATA0), 0xA3B);
    W(ADC + ADC_SRC0, 0);
}

/* I2C helpers: a driver-like sequence, polling PIRQSS like the PASIC driver does in early init */
static void i2c_ack_proto(void) { W(I2C + I2Cv2_PIRQSC, 0x7F); W(I2C + I2Cv2_ICR, 0x3F); }

TEST(sysregs_i2c_pmic)
{
    CHECK_EQ(R(I2C + I2Cv2_ID), 0xF057C012);
    W(I2C + I2Cv2_CLC, 1u << 8);
    W(I2C + I2Cv2_FDIVCFG, 0x00010008);
    W(I2C + I2Cv2_RUNCTRL, 1);
    W(I2C + I2Cv2_IMSC, I2Cv2_ISR_I2C_P_INT);
    CHECK_EQ(R(I2C + I2Cv2_BUSSTAT) & 3, I2Cv2_BUSSTAT_BS_FREE);

    /* write PMIC reg 0x20 <- 0x5A: [62 20 5A], stop on packet end */
    W(I2C + I2Cv2_ADDRCFG, I2Cv2_ADDRCFG_SOPE);
    W(I2C + I2Cv2_TPSCTRL, 3);
    W(I2C + I2Cv2_TXD, 0x005A2062);
    CHECK(R(I2C + I2Cv2_PIRQSS) & I2Cv2_PIRQSS_TX_END);
    CHECK(!(R(I2C + I2Cv2_PIRQSS) & I2Cv2_PIRQSS_NACK));
    CHECK_EQ(irq_level(PMB8876_I2C_PROTOCOL_IRQ), 1);
    CHECK_EQ(pmic_reg(0x20), 0x5A);
    CHECK_EQ(R(I2C + I2Cv2_BUSSTAT) & 3, I2Cv2_BUSSTAT_BS_FREE);
    i2c_ack_proto();
    CHECK_EQ(irq_level(PMB8876_I2C_PROTOCOL_IRQ), 0);

    /* read reg 0x00 (revision byte 0x85) and 0x1D..0x1E: write [62 00] (no stop), restart, [63] read 2 */
    W(I2C + I2Cv2_ADDRCFG, 0);
    W(I2C + I2Cv2_TPSCTRL, 2);
    W(I2C + I2Cv2_TXD, 0x00001D62);
    CHECK(R(I2C + I2Cv2_PIRQSS) & I2Cv2_PIRQSS_TX_END);
    i2c_ack_proto();
    W(I2C + I2Cv2_MRPSCTRL, 2);
    W(I2C + I2Cv2_TPSCTRL, 1);
    W(I2C + I2Cv2_TXD, 0x63);
    int polls = 0;
    while (!R(I2C + I2Cv2_FFSSTAT) && polls < 100000) polls++;
    CHECK_EQ(polls, 0);
    CHECK_EQ(R(I2C + I2Cv2_RXD) & 0xFFFF, 0x80B3);         /* regs 1D=B3, 1E=80 */
    CHECK_EQ(R(I2C + I2Cv2_RPSSTAT), 2);
    W(I2C + I2Cv2_ENDDCTRL, I2Cv2_ENDDCTRL_SETEND);
    CHECK_EQ(R(I2C + I2Cv2_BUSSTAT) & 3, I2Cv2_BUSSTAT_BS_FREE);
    i2c_ack_proto();

    /* revision via the same path */
    W(I2C + I2Cv2_TPSCTRL, 2);
    W(I2C + I2Cv2_TXD, 0x00000062);
    i2c_ack_proto();
    W(I2C + I2Cv2_MRPSCTRL, 1);
    W(I2C + I2Cv2_TPSCTRL, 1);
    W(I2C + I2Cv2_TXD, 0x63);
    CHECK_EQ(R(I2C + I2Cv2_RXD) & 0xFF, 0x85);
    W(I2C + I2Cv2_ENDDCTRL, I2Cv2_ENDDCTRL_SETEND);
    i2c_ack_proto();

    /* nobody at 0x50: NACK reported, bus free again */
    W(I2C + I2Cv2_ADDRCFG, I2Cv2_ADDRCFG_SOPE);
    W(I2C + I2Cv2_TPSCTRL, 2);
    W(I2C + I2Cv2_TXD, 0x000000A0);
    CHECK(R(I2C + I2Cv2_PIRQSS) & I2Cv2_PIRQSS_NACK);
    CHECK_EQ(R(I2C + I2Cv2_BUSSTAT) & 3, I2Cv2_BUSSTAT_BS_FREE);
    i2c_ack_proto();

    /* PowerOff detection (exit disabled for the test): reg 0x0E |= 4 */
    pmic_poweroff_exits = false;
    W(I2C + I2Cv2_TPSCTRL, 3);
    W(I2C + I2Cv2_TXD, 0x00140E62);
    CHECK_EQ(pmic_reg(0x0E), 0x14);
    pmic_set_reg(0x0E, 0x10);
    pmic_poweroff_exits = true;
    i2c_ack_proto();
    W(I2C + I2Cv2_IMSC, 0);
}

/* PMIC reg 0x05 (reason of the last power-down, read by the firmware once at boot for its turn-off log): must say
 * Shutdown_By_Register (0x08), not the emu table's 0x20 = "Undervoltage_REG_2a" (bug 2026-12-07, dev/pmic.c) */
TEST(sysregs_pmic_off_reason)
{
    CHECK_EQ(pmic_reg(0x05), 0x08);
    W(I2C + I2Cv2_CLC, 1u << 8);
    W(I2C + I2Cv2_FDIVCFG, 0x00010008);
    W(I2C + I2Cv2_RUNCTRL, 1);
    W(I2C + I2Cv2_ADDRCFG, 0);
    W(I2C + I2Cv2_TPSCTRL, 2);
    W(I2C + I2Cv2_TXD, 0x00000562);                 /* [62 05], no stop */
    i2c_ack_proto();
    W(I2C + I2Cv2_MRPSCTRL, 1);
    W(I2C + I2Cv2_TPSCTRL, 1);
    W(I2C + I2Cv2_TXD, 0x63);
    CHECK_EQ(R(I2C + I2Cv2_RXD) & 0xFF, 0x08);
    W(I2C + I2Cv2_ENDDCTRL, I2Cv2_ENDDCTRL_SETEND);
    CHECK_EQ(R(I2C + I2Cv2_BUSSTAT) & 3, I2Cv2_BUSSTAT_BS_FREE);
    i2c_ack_proto();
}

TEST(sysregs_sccu_sleep)
{
    CHECK(R(SCCU + SCCU_SCCUMSTA) & SCCU_SCCUMSTA_UC_ON);
    /* SCCTRL commands complete at once */
    W(SCCU + SCCU_SCCTRL, SCCU_SCCTRL_UCWUP);
    CHECK_EQ(R(SCCU + SCCU_SCCTRL), 0);
    /* sleep timer: NQTZ 0x97 -> 217 Hz, TDMINI 4 -> wake IRQ 64 after ~23 ms */
    W(SCCU + SCCU_WAKE_SRC, MOD_SRC_SRE);
    W(SCCU + SCCU_TDMINI, 4);
    W(SCCU + SCCU_SLPCTRL, SCCU_SLPCTRL_SLPEN);
    CHECK(R(SCCU + SCCU_SLPCTRL) & SCCU_SLPCTRL_SLPEN);
    CHECK_EQ(irq_level(PMB8876_SCCU_WAKE_IRQ), 0);
    uint64_t t0 = host_now_ns();
    while (host_now_ns() - t0 < 200000000ull && !irq_level(PMB8876_SCCU_WAKE_IRQ)) {
        struct timespec ts = { 0, 2000000 };
        nanosleep(&ts, NULL);
        timers_run_due();
    }
    uint64_t dt = host_now_ns() - t0;
    CHECK_EQ(irq_level(PMB8876_SCCU_WAKE_IRQ), 1);
    CHECK(dt > 15000000ull && dt < 150000000ull);
    CHECK_EQ(R(SCCU + SCCU_TDMOUT), 4);
    /* the overflow tick ends the sleep */
    t0 = host_now_ns();
    while (host_now_ns() - t0 < 100000000ull && (R(SCCU + SCCU_SLPCTRL) & SCCU_SLPCTRL_SLPEN)) {
        struct timespec ts = { 0, 2000000 };
        nanosleep(&ts, NULL);
        timers_run_due();
    }
    CHECK(!(R(SCCU + SCCU_SLPCTRL) & SCCU_SLPCTRL_SLPEN));
    W(SCCU + SCCU_WAKE_SRC, MOD_SRC_CLRR);
    CHECK_EQ(irq_level(PMB8876_SCCU_WAKE_IRQ), 0);
}

TEST(sysregs_misc)
{
    CHECK_EQ(R(PMB8876_EBU_BASE + EBU_ID), 0x0014C005);
    W(PMB8876_EBU_BASE + EBU_ADDRSEL1, 0xA8000041);
    CHECK_EQ(R(PMB8876_EBU_BASE + EBU_ADDRSEL1), 0xA8000041);
    CHECK(R(PMB8876_EBU_BASE + EBU_SDRMREF0) & EBU_SDRMREF_SELFRENST);
    /* USART0 (dev/cable.c): TXB "sent" ~100 us after the last write (TX/TB events from a timer, not synchronous) */
    CHECK_EQ(R(PMB8876_USART0_BASE + USART_ID), 0x000044F1);
    W(PMB8876_USART0_BASE + USART_IMSC, USART_IMSC_TB);
    W(PMB8876_USART0_BASE + USART_TXB, 'A');
    CHECK_EQ(R(PMB8876_USART0_BASE + USART_RIS) & 3, 0);
    { uint64_t t = host_now_ns(); while (host_now_ns() - t < 300000) {} }
    timers_run_due();
    CHECK_EQ(R(PMB8876_USART0_BASE + USART_RIS) & 3, 3);
    CHECK_EQ(irq_level(PMB8876_USART0_TBUF_IRQ), 1);
    W(PMB8876_USART0_BASE + USART_ICR, 3);
    CHECK_EQ(irq_level(PMB8876_USART0_TBUF_IRQ), 0);
    W(PMB8876_USART0_BASE + USART_IMSC, 0);
    CHECK_EQ(R(PMB8876_USART0_BASE + USART_FSTAT), 0);
    /* CLC DISS follows DISR */
    W(PMB8876_USART1_BASE + 0, 1);
    CHECK_EQ(R(PMB8876_USART1_BASE + 0), 3);
    /* USB: id at 0x808 */
    CHECK_EQ(R(PMB8876_USB_BASE + USB_ID), 0xF047C012);
    /* MMICIF at F8000000 is its own window (not folded onto EBU) */
    CHECK_EQ(R(0xF8000008), 0xF053C012);
    W(0xF8000040, 0x1234);
    CHECK_EQ(R(0xF8000040), 0x1234);
    CHECK_EQ(R(PMB8876_EBU_BASE + 0x40) == 0x1234, 0);
    /* empty windows */
    CHECK_EQ(R(0xF3300010), 0);
    W(0xF7400F80, 5);
    CHECK_EQ(R(0xF7400F80), 0);
    CHECK_EQ(R(0xFA123454), 0);
    CHECK_EQ(R(0xC0000000), 0);
}
