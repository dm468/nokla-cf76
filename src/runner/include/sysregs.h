/* sysregs.h — system register blocks and slow peripherals of PMB8876 (M1-T6a, DESIGN §5 rows sysregs, i2c+pmic):
 *   dev/scu.c    EBU F0000000, SCU F4400000 (WDT ignored, EXTI0-7, DSP SRC 57-60, reset -> exit), CGU F4500000
 *                (PLL locks at once), SCCU F4600000 (sleep timer + wake IRQ 64)
 *   dev/gpio.c   GPIO/PCL F4300000, fixed inputs from board siemens-el71.toml (HWID 407, cable, MMC_CD=0), slider = 2 hall sensors
 *   dev/adc.c    ADC F4C00000, board [analog] inputs (battery 3.7 V via M_1 divider, M_0/M_7/M_9 resistors)
 *   dev/i2c.c    I2C v2 F7600000 (single/burst/protocol/error IRQ 155-158), bus with attachable slaves
 *   dev/pmic.c   Dialog D1094xx @0x31 rev 0xED; PowerOff (reg 0x0E bit 2) -> runner exit
 *   dev/misc_periph.c  USART0/1, SSC, USB, USIF, CIF, MMICIF register files + empty windows (F3300000,
 *                F7200000, F7400000, F9/FA/FB000000, C0000000): zeros + first-access journal
 * Everything runs on thread F (device callbacks).  The functions below are the hooks other models use. */
#pragma once
#include "el71.h"

/* ---- GPIO (pins 0..113) ---- */
#define GPIO_NPINS 114
void gpio_set_input(unsigned pin, int level);     /* external level on a pin (keys, slider, card detect) */
int  gpio_get_input(unsigned pin);
int  gpio_get_output(unsigned pin);               /* level the firmware drives (manual+out), -1 if not output */
uint32_t gpio_get_pin_reg(unsigned pin);          /* raw PIN register (PS/IS/OS/DIR/DATA) */
/* EL71 slider (Nokia flip) = two hall sensors, firmware A05185CC/A04B8110 (pin 1 = magnet away):
 *   open   = SW1 1, SW2 0      closed = SW1 0, SW2 1      moving = both 1
 * gpio_slider_set passes through "moving" (the pin going to 1 first), so the firmware sees the usual
 * sequence; edges reach EXTI7 (SW1) / EXTI1 (SW2) once the firmware has muxed the pins.  Thread F or before
 * the guest runs.  Power-on default: open. */
void gpio_slider_set(int open);
int  gpio_slider_closed(void);                    /* SW1 0 + SW2 1 (any thread; racy read is fine) */
/* listener for firmware-driven output changes (e.g. backlight enable, DIF reset); one global hook */
extern void (*gpio_output_hook)(unsigned pin, int level);
/* named pins used by the board (PMB8876 numbering) */
#define GPIO_PIN_AC_RX          11   /* USART0_RXD */
#define GPIO_PIN_AC_RTS         14   /* USART0_CTS */
#define GPIO_PIN_OPEN_CLOSE_SW2 39   /* DIF_HD: slider hall sensor 2, 0 = open end; EXTI1 (IS = ALT2) */
#define GPIO_PIN_HW_DET_TYPE3   66   /* PIPESTAT2 */
#define GPIO_PIN_HW_DET_TYPE2   67   /* PIPESTAT1 */
#define GPIO_PIN_HW_DET_TYPE1   68   /* PIPESTAT0 */
#define GPIO_PIN_HW_DET_TYPE4   69   /* TRACEPKT0 */
#define GPIO_PIN_HW_DET_BT      70   /* TRACEPKT1 */
#define GPIO_PIN_HW_DET_BAND    72   /* TRACEPKT3 */
#define GPIO_PIN_MMC_CD         77   /* FCDP_RB, 0 = no card (as in pmb887x-emu) */
#define GPIO_PIN_OPEN_CLOSE_SW1 99   /* MMCI_DAT1: slider hall sensor 1, 0 = closed end; EXTI7 (IS = ALT2) */
#define GPIO_PIN_LED_FL_OFF     43   /* T_OUT0: flash LED cut-off (firmware: ALT output, unused by torch/flash) */
#define GPIO_PIN_LED_FL_EN      63   /* DSPIN1: camera flash / torch LED on (manual out, 1 = lit), dev/flashled.c */
#define GPIO_PIN_LED_FL_TRIG   112   /* I2S1_CLK1: flash LED strobe (firmware: ALT output, stays low) */

/* ---- SCU ---- */
void scu_exti_input(unsigned n, int level);       /* EXTI0..7 pin level (edge per SCU_EXTI_EDGE -> SRC) */
void scu_exti_set_level(unsigned n, int level);   /* set the EXTI level without an edge (pin re-muxed) */
void scu_dsp_irq(unsigned n);                     /* DSP -> ARM request n=0..3: SCU DSP_SRCn SETR (IRQ 57+n) */
uint32_t scu_get_dmars(void);                     /* DMA request select (for the DMAC model) */
extern void (*scu_dsp_int_hook)(uint32_t dsp_int);  /* ARM -> DSP request bits written to SCU_DSP_INT */
extern void (*scu_rst_req_hook)(uint32_t rst_req);  /* SCU_RST_REQ writes (DSP/USB/DMA/I2C resets) */

/* ---- GPTU (dev/gptu.c) ---- */
void gptu0_camera_vsync(void);                    /* CIF frame start = GPTU0 T2A/T2B external start (flash sync) */
uint64_t gptu0_split_starts(int k);               /* T2A (0) / T2B (1) starts in split mode (tests) */

/* ---- CGU (Hz) ---- */
uint32_t cgu_fosc(void);    /* 26 MHz crystal */
uint32_t cgu_fsys(void);
uint32_t cgu_fcpu(void);
uint32_t cgu_fahb(void);
uint32_t cgu_fstm(void);

/* ---- ADC: board analog inputs M0..M10 ---- */
enum { ADC_IN_NONE, ADC_IN_RESISTOR, ADC_IN_DIVIDER, ADC_IN_VOLTAGE };
void adc_set_input(unsigned n, int type, uint32_t r1, uint32_t r2, uint32_t value_mv);

/* ---- I2C bus (7-bit addresses) ---- */
typedef struct i2c_slave_ops {
    int  (*start)(void *opaque, bool is_read);   /* 0 = ACK */
    int  (*send)(void *opaque, uint8_t b);       /* 0 = ACK */
    uint8_t (*recv)(void *opaque);
    void (*stop)(void *opaque);
} i2c_slave_ops_t;
int  i2c_attach(uint8_t addr, const i2c_slave_ops_t *ops, void *opaque, const char *name);

/* ---- PMIC D1094xx ---- */
uint8_t pmic_reg(uint8_t r);
void    pmic_set_reg(uint8_t r, uint8_t v);       /* host side (e.g. charger/keys status) */
extern bool pmic_poweroff_exits;                  /* default true: PowerOff -> runner_exit(0) */
extern void (*pmic_write_hook)(uint8_t reg, uint8_t val);   /* firmware writes (backlight, vibra...) */
extern void (*pmic_read_hook)(uint8_t reg);                  /* firmware reads (before reg_id++) */

/* exit codes used by this module */
#define EXIT_GUEST_POWEROFF 0
#define EXIT_GUEST_RESET    5
