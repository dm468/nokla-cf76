/* dev/pmic.c — Dialog D1094xx power ASIC ("PASIC") on I2C address 0x31, revision 0xED.  M1-T6a.
 * Port of pmb887x-emu i2c/d1094xx.c (GPL-2.0): 256 8-bit registers with auto-increment; first byte of a write is the
 * register index.  Initial values = emu table regs_D1094ED (x75/x85 platform), as the reference emu uses for EL71.
 * PowerOff: firmware PASIC_PowerOff (A04FD51C) sets bit 2 of register 0x0E -> runner exit EXIT_GUEST_POWEROFF
 * (disable with pmic_poweroff_exits = false). */
#include <string.h>
#include <stdlib.h>
#include "dev.h"
#include "decode.h"
#include "log.h"
#include "sysregs.h"
#include "baseband.h"

#define PMIC_ADDR       0x31
#define REG_POWER       0x0E
#define POWER_OFF_BIT   0x04
#define REG_MONO_CONTROL 0x42
#define MONO_KEY_CLICK_EN 0x08
/* Register 0x05 = reason of the last power-down, read once at boot (0.9 s, A0561038 -> A04FD4E8 -> callback
 * A05610B8 via the decode at A057D104): 0x00 No_Reason_Stored, 0x01 Overvoltage_VBATT, 0x02 WatchDog_max_Time,
 * 0x04 WatchDog_min_Time, 0x08 Shutdown_By_Register, 0x10 Undervoltage_REG_1, 0x20 Undervoltage_REG_2a, 0x40
 * Undervoltage_REG_3, other Undervoltage_VBATT (names: A04FD558).  The emu table has 0x20, so every EL71 boot
 * here recorded "previous switch-off: Undervoltage_REG_2a" in its turn-off log (A04E6084, "TurnOff..." + reason).
 * The runner's power-downs are all clean register shutdowns (PASIC_PowerOff, runner exit): 0x08 = the reason the
 * firmware itself treats as normal (A05610AC -> A04FD6C4: reason 6 -> only a counter, no log record). */
#define REG_OFF_REASON  0x05
#define OFF_REASON_REGISTER 0x08

static const uint8_t regs_D1094ED[256] = {
    0x85, 0x00, 0x00, 0x00, 0x00, 0x20, 0x2F, 0x09, 0x00, 0xFF, 0x06, 0x01, 0x06, 0x00, 0x10, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB3, 0x80, 0x0C,
    0x00, 0x00, 0x00, 0x20, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x85, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2F, 0x09, 0x00, 0xFF, 0x06, 0x01, 0x06, 0x00, 0x10, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB3, 0x80, 0x0C,
    0x00, 0x00, 0x00, 0x20, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static struct {
    uint8_t regs[256];
    uint8_t reg_id;
    unsigned wcycle;
    uint64_t nread, nwrite;
} p;

bool pmic_poweroff_exits = true;
void (*pmic_write_hook)(uint8_t reg, uint8_t val);
void (*pmic_read_hook)(uint8_t reg);   /* after a firmware read (hwlink: clear-on-read IRQ status) */

uint8_t pmic_reg(uint8_t r) { return p.regs[r]; }
void pmic_set_reg(uint8_t r, uint8_t v) { p.regs[r] = v; }

static int pmic_start(void *o, bool rd) { p.wcycle = 0; return 0; }
static void pmic_stop(void *o) { p.wcycle = 0; }

static uint8_t pmic_recv(void *o)
{
    uint8_t v = p.regs[p.reg_id];
    LOGT("pmic", "R %02x = %02x", p.reg_id, v);
    if (pmic_read_hook) pmic_read_hook(p.reg_id);
    p.nread++;
    p.reg_id++;
    return v;
}

static int pmic_send(void *o, uint8_t b)
{
    if (p.wcycle++ == 0) { p.reg_id = b; return 0; }
    uint8_t r = p.reg_id++;
    uint8_t old = p.regs[r];
    p.regs[r] = b;
    p.nwrite++;
    static int wlog = -1;                       /* EL71_PMIC_LOG=1: changed writes at info level (sound survey) */
    if (wlog < 0) wlog = getenv("EL71_PMIC_LOG") != NULL;
    if (old != b) { if (wlog) LOGI("pmic", "W %02x <- %02x (was %02x) pc=%08x", r, b, old, bus_cur_pc);
                    else LOGD("pmic", "W %02x <- %02x (was %02x) pc=%08x", r, b, old, bus_cur_pc); }
    if (pmic_write_hook) pmic_write_hook(r, b);
    /* D1094XX_MONO_CONTROL_KEY_CLICK_EN: the firmware's key click (P_PlayClick A06E2886 writes it on every key press,
     * the bit stays set in its shadow) -> one click per write (dev/dsp_audio.c) */
    if (r == REG_MONO_CONTROL && (b & MONO_KEY_CLICK_EN)) dsp_audio_click();
    if (r == REG_POWER && (b & POWER_OFF_BIT) && !(old & POWER_OFF_BIT)) {
        LOGW("pmic", "PowerOff requested (reg %02x <- %02x) pc=%08x", r, b, bus_cur_pc);
        if (pmic_poweroff_exits) runner_exit(EXIT_GUEST_POWEROFF);
    }
    return 0;
}

static const i2c_slave_ops_t pmic_ops = { pmic_start, pmic_send, pmic_recv, pmic_stop };

static void pmic_reset(void)
{
    memcpy(p.regs, regs_D1094ED, sizeof p.regs);
    p.regs[REG_OFF_REASON] = OFF_REASON_REGISTER;
    if (getenv("EL71_PMIC_REG05")) p.regs[REG_OFF_REASON] = (uint8_t)strtoul(getenv("EL71_PMIC_REG05"), NULL, 0);   /* test knob */
    p.reg_id = 0;
    p.wcycle = 0;
}

static void pmic_fini(void)
{
    if (p.nread || p.nwrite)
        LOGI("pmic", "D1094ED: %llu reads, %llu writes", (unsigned long long)p.nread, (unsigned long long)p.nwrite);
}

static int pmic_init(void)
{
    pmic_reset();
    return i2c_attach(PMIC_ADDR, &pmic_ops, NULL, "d1094xx");
}

EL71_DEVICE(pmic, .init = pmic_init, .reset = pmic_reset, .fini = pmic_fini, .prio = 24);
