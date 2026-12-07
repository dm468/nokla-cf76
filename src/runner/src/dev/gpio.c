/* dev/gpio.c — GPIO / Port Control Logic F4300000 (PMB8876, 114 pins).  M1-T6a.
 * Port of pmb887x-emu gpio.c (GPL-2.0) + the fixed inputs of bsp board siemens-el71.toml / siemens-sg2-elka.toml:
 *   AC_RTS/AC_RX (cable detect; the emu board has 1 = data cable DCA-510 plugged; here 0 = nothing plugged, dev/cable.c
 *   raises both only while a PC client is connected: a plugged cable is an accessory that locks the vibra), HW_DET_MOB_TYPE1..4 = 0,0,0,1 (HWID 407), HW_DET_BLUETOOTH=0, BAND_SEL=0,
 *   everything else 0 (MMC_CD=0: no card, as in the emu).
 * Slider (Nokia flip): two hall sensors OPEN_CLOSE_SW1 (pin 99) / SW2 (pin 39), see sysregs.h gpio_slider_set.
 *   The emu toml has only "OPEN_CLOSE_SW2 = 1" (SW1 = 0), which the firmware decodes as CLOSED (keypad
 *   locked by a short red, no soft keys); we start OPEN (SW1 = 1, SW2 = 0) like the Nokia in use.
 * PIN register: IS (alt input select), OS (alt output select), PS (0 = alt, 1 = manual), DATA, DIR, ...
 * Reads of an input pin return the external level in DATA.  Pins routed to SCU EXTI (cpu_modules.c table) forward
 * their level to scu_exti_input() while the pin selects that alternate input. */
#include <string.h>
#include "dev.h"
#include "decode.h"
#include "log.h"
#include "pmb_mod.h"
#include "sysregs.h"
#include "input.h"

static struct {
    pmod_clc_t clc;
    uint32_t pins[GPIO_NPINS];
    uint32_t mon_cr[4];
    uint8_t in[GPIO_NPINS];       /* external level */
    int8_t out[GPIO_NPINS];       /* last driven output level, -1 = not driving */
} g;

void (*gpio_output_hook)(unsigned pin, int level);

/* PMB8876 pin -> EXTI routing (pmb887x-emu gen/cpu_modules.c pmb8876_scu_gpios): {pin, exti, alt input}.
 * "alt" is the emu's ALTn index: pin_altN_out = pins_out[N + 1], i.e. the pin's IS field = ALTn = N + 1
 * (GPIO_IS_ALT0 = 1).  EL71 programs DIF_HD (slider) with IS = 3 = ALT2 -> EXTI1. */
static const struct { uint8_t pin, exti, mux; } exti_map[] = {
    { 0, 0, 2 },  { 7, 1, 2 },  { 16, 3, 3 }, { 18, 0, 3 }, { 28, 6, 2 }, { 29, 2, 2 }, { 31, 3, 3 },
    { 39, 1, 2 }, { 44, 5, 4 }, { 47, 6, 4 }, { 50, 5, 4 }, { 51, 7, 4 }, { 56, 4, 1 }, { 58, 4, 3 },
    { 98, 4, 1 }, { 101, 6, 2 }, { 108, 5, 1 },
    { 99, 7, 2 },   /* MMCI_DAT1 = OPEN_CLOSE_SW1: not in the emu table; EL71 sets IS = ALT2 and its slider ISR
                     * A0518EA0 owns IRQ id 7 = SRC F44000FC = EXTI7 (A0548564 table) */
};

static unsigned mux_is(unsigned pin)
{
    uint32_t v = g.pins[pin];
    return (v & GPIO_PS) == GPIO_PS_ALT ? (v & GPIO_IS) >> GPIO_IS_SHIFT : 0;
}

/* edge = true: the pin level changed; false: the pin was just (re)connected to EXTI, take its level silently */
static void route_exti(unsigned pin, bool edge)
{
    unsigned m = mux_is(pin);
    if (!m) return;
    for (unsigned i = 0; i < ARRAY_SIZE(exti_map); i++)
        if (exti_map[i].pin == pin && exti_map[i].mux + 1u == m) {
            if (edge) scu_exti_input(exti_map[i].exti, g.in[pin]);
            else scu_exti_set_level(exti_map[i].exti, g.in[pin]);
        }
}

static void sync_output(unsigned pin)
{
    uint32_t v = g.pins[pin];
    int lv = -1;
    if ((v & GPIO_PS) == GPIO_PS_MANUAL && (v & GPIO_DIR) == GPIO_DIR_OUT) lv = (v & GPIO_DATA) == GPIO_DATA_HIGH;
    if (lv != g.out[pin]) {
        g.out[pin] = (int8_t)lv;
        if (lv >= 0) {
            LOGD("gpio", "pin %u out -> %d pc=%08x", pin, lv, bus_cur_pc);
            if (gpio_output_hook) gpio_output_hook(pin, lv);
        }
    }
}

void gpio_set_input(unsigned pin, int level)
{
    if (pin >= GPIO_NPINS) return;
    uint8_t lv = level != 0;
    if (g.in[pin] == lv) return;
    g.in[pin] = lv;
    LOGD("gpio", "pin %u input -> %u", pin, lv);
    route_exti(pin, true);
}
int gpio_get_input(unsigned pin) { return pin < GPIO_NPINS ? g.in[pin] : 0; }
int gpio_get_output(unsigned pin) { return pin < GPIO_NPINS ? g.out[pin] : -1; }
uint32_t gpio_get_pin_reg(unsigned pin) { return pin < GPIO_NPINS ? g.pins[pin] : 0; }

static uint32_t gpio_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = 0;
    if (a == GPIO_CLC) v = pmod_clc_get(&g.clc);
    else if (a == GPIO_ID) v = 0xF023C032;
    else if (a >= GPIO_MON_CR1 && a <= GPIO_MON_CR4) v = g.mon_cr[(a - GPIO_MON_CR1) / 4];
    else if (a >= GPIO_PIN0 && a < GPIO_PIN0 + 4 * GPIO_NPINS) {
        unsigned id = (a - GPIO_PIN0) / 4;
        v = g.pins[id];
        bool in_manual = (v & GPIO_PS) == GPIO_PS_MANUAL && (v & GPIO_DIR) == GPIO_DIR_IN;
        bool in_alt = (v & GPIO_PS) == GPIO_PS_ALT && (v & GPIO_OS) == GPIO_OS_NONE;
        if (in_manual || in_alt) v = (v & ~GPIO_DATA) | (g.in[id] ? GPIO_DATA_HIGH : GPIO_DATA_LOW);
    } else if (log_once(((uint64_t)bus_cur_pc << 32) | (PMB8876_GPIO_BASE + a)))
        LOGW("gpio", "unmodelled R %08x pc=%08x", PMB8876_GPIO_BASE + a, bus_cur_pc);
    return pmod_rd_sub(v, off, size);
}

static void gpio_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (a == GPIO_CLC) pmod_clc_set(&g.clc, pmod_wr_sub(pmod_clc_get(&g.clc), off, val, size));
    else if (a >= GPIO_MON_CR1 && a <= GPIO_MON_CR4) {
        uint32_t *p = &g.mon_cr[(a - GPIO_MON_CR1) / 4];
        *p = pmod_wr_sub(*p, off, val, size);
    } else if (a >= GPIO_PIN0 && a < GPIO_PIN0 + 4 * GPIO_NPINS) {
        unsigned id = (a - GPIO_PIN0) / 4;
        unsigned old_mux = mux_is(id);
        g.pins[id] = pmod_wr_sub(g.pins[id], off, val, size);
        sync_output(id);
        if (mux_is(id) != old_mux) route_exti(id, false);
    } else if (log_once(((uint64_t)bus_cur_pc << 32) | (PMB8876_GPIO_BASE + a) | 1))
        LOGW("gpio", "unmodelled W %08x <- %08x pc=%08x", PMB8876_GPIO_BASE + a, val, bus_cur_pc);
}
static const mmio_ops_t gpio_ops = { gpio_read, gpio_write };

static void gpio_reset(void)
{
    memset(&g, 0, sizeof g);
    pmod_clc_init(&g.clc);
    for (unsigned i = 0; i < GPIO_NPINS; i++) {
        g.pins[i] = GPIO_PS_MANUAL | GPIO_DIR_IN | GPIO_ENAQ_ON | GPIO_PDPU_PULLDOWN | GPIO_PPEN_PUSHPULL;
        g.out[i] = -1;
    }
    /* board fixed inputs (siemens-sg2-elka.toml + siemens-el71.toml) */
    g.in[GPIO_PIN_AC_RTS] = 0;                  /* no data cable (dev/cable.c plugs it while a client is connected) */
    g.in[GPIO_PIN_AC_RX] = 0;
    g.in[GPIO_PIN_HW_DET_TYPE1] = 0;
    g.in[GPIO_PIN_HW_DET_TYPE2] = 0;
    g.in[GPIO_PIN_HW_DET_TYPE3] = 0;
    g.in[GPIO_PIN_HW_DET_TYPE4] = 1;
    g.in[GPIO_PIN_HW_DET_BT] = 0;
    g.in[GPIO_PIN_HW_DET_BAND] = 0;
    g.in[GPIO_PIN_OPEN_CLOSE_SW1] = 1;          /* slider open */
    g.in[GPIO_PIN_OPEN_CLOSE_SW2] = 0;
    g.in[GPIO_PIN_MMC_CD] = 0;
}

void gpio_slider_set(int open)
{
    /* open: the magnet leaves sensor 1 (SW1 -> 1, "moving" = both 1), then reaches sensor 2 (SW2 -> 0) */
    unsigned leave = open ? GPIO_PIN_OPEN_CLOSE_SW1 : GPIO_PIN_OPEN_CLOSE_SW2;
    unsigned reach = open ? GPIO_PIN_OPEN_CLOSE_SW2 : GPIO_PIN_OPEN_CLOSE_SW1;
    gpio_set_input(leave, 1);
    gpio_set_input(reach, 0);
}
int gpio_slider_closed(void) { return !g.in[GPIO_PIN_OPEN_CLOSE_SW1] && g.in[GPIO_PIN_OPEN_CLOSE_SW2]; }

/* input.h switch sink (thread F): flip/slider -> hall sensors SW1/SW2, edges to EXTI7/EXTI1 when muxed */
static void gpio_switch(int sw, int state)
{
    if (sw != SW_SLIDER) return;
    gpio_slider_set(state);
    LOGI("gpio", "slider %s (OPEN_CLOSE_SW1 = %d, SW2 = %d)", state ? "open" : "closed",
         g.in[GPIO_PIN_OPEN_CLOSE_SW1], g.in[GPIO_PIN_OPEN_CLOSE_SW2]);
}

static int gpio_init(void)
{
    gpio_reset();
    input_set_switch_sink(gpio_switch);
    return mmio_map(PMB8876_GPIO_BASE, 0x200, &gpio_ops, NULL, "gpio");
}

EL71_DEVICE(gpio, .init = gpio_init, .reset = gpio_reset, .prio = 21);
