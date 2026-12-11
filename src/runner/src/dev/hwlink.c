/* dev/hwlink.c — real Nokia 2780 hardware state -> EL71 models (battery+HW task, see include/hwlink.h).
 *   battery : /sys/class/power_supply/battery (capacity, temp) + usb/ac online -> ADC M1 (battery voltage through
 *             the 330k/220k divider, the only input the firmware's capacity estimate uses), ADC M0 (battery NTC),
 *             charger -> PMIC D1094xx IRQ_STATUS_1 bit 0 + CHARGE_STATUS 0x11, PMIC INT line = GPIO 56 (EXTI4,
 *             pasic_irq_init A04FA29C).  Capacity/temp every --hw period (30 s); usb/ac online polled
 *             every 0.5 s.  The firmware's status-bar icon follows only its periodic capacity update (HLE stub
 *             PWCS_UpdateCapacity below, normally every 60 s); on a charger/level change pwcs_kick() makes its own
 *             5-s PWCS tick (GBS timer 0x43B, event 13 -> A01A97AC) run that update at once -> icon after 1..5.5 s.
 *             Capacity <= 5 % (Nokia < 5 %) = EL71 low-battery warning; never 0, ADC stays 4.19 V: no self power-off.
 *   vibra   : PASIC_SetVibra (A04FBC84) writes PMIC reg 0x47 = power*84/100 (0 = off) -> /sys/class/leds/vibrator
 *             (never written while /data/local/el71n/NO_VIBRA or /data/local/tmp/el71n/NO_VIBRA exists)
 *   panel   : hwlink_slider_closed() is read by fb.c: flip closed -> FBIOBLANK powerdown + backlight 0.
 * Threads: "hw" (sysfs reads, vibrator writes); the model side runs in an htimer callback on thread F. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <time.h>
#include "dev.h"
#include "log.h"
#include "ipc.h"
#include "timers.h"
#include "sysregs.h"
#include "hwlink.h"
#include "mem.h"
#include "hle.h"
#include "cpu_regs.h"

const char *hwlink_opt;           /* --hw LIST (main.c) */
uint64_t adc_conversions(void);   /* dev/adc.c */

#define PM_IRQ_STATUS_1   0x01
#define PM_IRQ_MASK_1     0x03
#define PM_CHARGE_STATUS  0x11
#define PM_VIBRA          0x47
#define PIN_PMIC_INT      56          /* EXTI4 alt 1 */
#define BOOT_MV           4190        /* ADC battery voltage: the firmware keeps a steady 68 % estimate */
#define BOOT_S            25          /* charger state goes to the PMIC only after the firmware booted */
#define BATT_DIR          "/sys/class/power_supply/"
#define VIB_DIR           "/sys/class/leds/vibrator/"
#define NO_VIBRA_FLAG     "/data/local/el71n/NO_VIBRA"      /* user switch: never touch the Nokia vibrator */
#define NO_VIBRA_FLAG2    "/data/local/tmp/el71n/NO_VIBRA"
#define CHG_POLL_MS       500         /* usb/ac online poll (cheap): charger plug shows in EL71 within ~1-2 s */
#define APPLY_MS          250         /* model-side tick on thread F */
/* PWCS 1-s supervision (A01A91C0): u16 period at A8E0736C (60 s, 5 s when low), u16 counter at A8E0736E;
 * counter >= period -> A01A969C -> ... -> A01A9254 -> PWCS_UpdateCapacity (A01A86C8) in the firmware's own task. */
#define PWCS_PERIOD       0xA8E0736Cu
#define PWCS_COUNTER      0xA8E0736Eu
/* PWCS state machine (5-s tick A01A97AC, dispatch on the u8 at A8E07371, A8E07370 = state to return to):
 * state 5 = "battery empty" countdown, entered by A01A96CC when the voltage estimate u16 A8D83792 <= the cut-off
 * pair u16 A8D83858/A8D8385A (3543/3473 mV on this image; A01A9220 -> A01A4318) or by the under-voltage check
 * A01A94E0 (GetAkku(0,1..5) vs config 3050/3510 mV); in state 5 A01A92B0 repeats the warning every 20 s and after
 * >= 60 s without charger calls A01A953C: flag u32 A8D837AC = 1 -> A01A4488 -> SwitchPhoneOff (EL71 powers off). */
#define PWCS_STATE        0xA8E07370u
#define PWCS_VEST         0xA8D83792u
#define PWCS_CUTOFF       0xA8D83858u
#define PWCS_OFF_FLAG     0xA8D837ACu
#define PWCS_ST_EMPTY     5
#define EMPTY_PCT         2           /* Nokia level at/below which EL71's own "battery empty" switch-off may run */

static struct {
    int sys, dump, period_s, sweep;
    int o_pct, o_mv, o_chg, o_temp;   /* overrides, -1 = none (temp: 0.1 C, -1000 = none) */
    /* published by thread hw, applied on thread F */
    volatile int pct, chg, temp, gen;
    int applied_gen, cur_mv, cur_chg, cur_temp, cur_pct;
    htimer_t *ht;
    int wakefd[2];
    volatile int vib_want;            /* 0..84 */
    int vib_set;
    void (*prev_hook)(uint8_t, uint8_t);
    void (*prev_rd_hook)(uint8_t);
    uint64_t n_vib, n_chg_events, n_cap_updates, n_empty_cancel;
    volatile int sys_ok;              /* sysfs battery capacity read at least once */
    const char *root;                 /* power_supply dir (root=DIR for PC tests with fake files) */
    int kick_pending;                 /* ticks left to force the firmware's capacity update */
    uint64_t t0, chg_change_ns;
} hw = { .o_pct = -1, .o_mv = -1, .o_chg = -1, .o_temp = -1000, .period_s = 30, .vib_set = -1,
         .wakefd = { -1, -1 }, .cur_chg = -1, .cur_pct = -1, .root = BATT_DIR };

/* ---------- capacity <-> battery voltage (EL71 firmware curve; see hwlink_mv_for_pct) ---------- */
/* Li-ion open-circuit curve, mV at 0,10,..,100 %.  Calibrated against the firmware's own capacity estimate
 * (A8D83788 = GetAkkuCapacity) with --hw dump,sweep on the PC; see STATUS.md battery+HW. */
static const int curve_mv[11] = { 3450, 3600, 3680, 3730, 3770, 3810, 3870, 3940, 4020, 4100, 4190 };

int hwlink_mv_for_pct(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    int i = pct / 10, f = pct % 10;
    if (i >= 10) return curve_mv[10];
    return curve_mv[i] + (curve_mv[i + 1] - curve_mv[i]) * f / 10;
}

/* battery NTC on M0: the board default 9300 Ohm; beta model R = R0 * exp(B (1/T - 1/T0)) through (25 C, 9300) */
static double exp_approx(double x)        /* no libm in the static link: (1 + x/2^16)^(2^16) */
{
    double r = 1.0 + x / 65536.0;
    for (int i = 0; i < 16; i++) r *= r;
    return r;
}

static uint32_t ntc_ohm(int t_dc)
{
    double t = t_dc / 10.0 + 273.15, t0 = 298.15;
    double r = 9300.0 * exp_approx(3435.0 * (1.0 / t - 1.0 / t0));
    if (r < 500) r = 500;
    if (r > 200000) r = 200000;
    return (uint32_t)r;
}

/* ---------- thread F side ---------- */
static void pmic_irq_update(void)
{
    int pending = (pmic_reg(PM_IRQ_STATUS_1) & ~pmic_reg(PM_IRQ_MASK_1) & 0x3F) != 0;
    gpio_set_input(PIN_PMIC_INT, pending);
}

void pm_activity(const char *why);
static void charger_event(int on)
{
    pmic_set_reg(PM_CHARGE_STATUS, on ? 0x9F : 0x00);       /* ((raw >> 5) + 1) * 200 = 1000 mA */
    pmic_set_reg(PM_IRQ_STATUS_1, pmic_reg(PM_IRQ_STATUS_1) | 0x01 | 0x08);
    hw.n_chg_events++;
    gpio_set_input(PIN_PMIC_INT, 0);                         /* rising edge if unmasked */
    pmic_irq_update();
    LOGI("hw", "charger %s (PMIC IRQ_STATUS_1 %02x, mask %02x)", on ? "connected" : "removed",
         pmic_reg(PM_IRQ_STATUS_1), pmic_reg(PM_IRQ_MASK_1));
}

/* firmware reads of the PMIC (thread F): IRQ status registers are clear-on-read */
static void pmic_rd_hook(uint8_t reg)
{
    if (hw.prev_rd_hook) hw.prev_rd_hook(reg);
    if (reg == PM_IRQ_STATUS_1 && pmic_reg(reg)) {
        LOGD("hw", "PMIC IRQ_STATUS_1 %02x read, cleared", pmic_reg(reg));
        pmic_set_reg(reg, 0);
        pmic_irq_update();
    }
}

static void dump_fw(const char *why)
{
    /* firmware battery state: GetAkkuCapacity (A01A3224) = u16 at A8D83788; GetAkku(p1,p2) (A01A75D4):
     * idx = u8 A8D8462C[p1*10+p2], value = u16 at *(u32 *)A8D84358 + idx*8 + 2 (idx < 0x80) */
    const volatile uint16_t *cap = (const volatile uint16_t *)0xA8D83788u;
    const volatile uint8_t *tab = (const volatile uint8_t *)0xA8D8462Cu;
    uint32_t base = *(const volatile uint32_t *)0xA8D84358u;
    char buf[256];
    int n = 0;
    static const uint8_t q[][2] = { { 0, 9 }, { 1, 3 }, { 0, 2 }, { 0, 0 }, { 0, 1 }, { 1, 0 }, { 1, 1 }, { 2, 0 }, { 3, 3 }, { 0, 3 } };
    for (unsigned i = 0; i < sizeof q / sizeof q[0] && n < (int)sizeof buf - 32; i++) {
        uint8_t idx = tab[q[i][0] * 10 + q[i][1]];
        int v = -1;
        if (idx < 0x80 && base >= 0xA8000000u && base < 0xA9000000u)
            v = *(const volatile uint16_t *)(uintptr_t)(base + idx * 8u + 2);
        n += snprintf(buf + n, sizeof buf - n, " (%u,%u)=%d", q[i][0], q[i][1], v);
    }
    {   /* attached accessories (A0544C30 = "an accessory blocks the vibra": list at *(A8E26FCC+8), type byte at +4) */
        char ab[256];
        int an = 0;
        ab[0] = 0;
        uint32_t node = *(const volatile uint32_t *)0xA8E26FD4u;
        for (int k = 0; k < 8 && node >= 0xA8000000u && node < 0xAE000000u && mem_readable(node, 8); k++) {
            char nm[24] = "", id[24] = "";
            for (int f = 0; f < 2; f++) {      /* +8 ID string, +12 name string (A0544EF0 " %s\n ID: %s") */
                uint32_t sp = *(const volatile uint32_t *)(uintptr_t)(node + (f ? 8 : 12));
                char *d = f ? id : nm;
                for (int i = 0; i < 23 && sp >= 0xA0000000u && mem_readable(sp + i, 1); i++) {
                    char c = *(const volatile char *)(uintptr_t)(sp + i);
                    if (!c) break;
                    d[i] = c >= 32 && c < 127 ? c : '?';
                }
            }
            an += snprintf(ab + an, sizeof ab - an, " %02x \"%s\" id \"%s\"",
                           *(const volatile uint8_t *)(uintptr_t)(node + 4), nm, id);
            node = *(const volatile uint32_t *)(uintptr_t)node;
        }
        LOGI("hw", "fw accessories: on=%u list%s", *(const volatile uint8_t *)0xA8E26FCCu, an ? ab : " (none)");
    }
    LOGI("hw", "fw state: chgflag(A8D837A4)=%u chgstate(A8E07366)=%u icon(A8D83784)=%u A8D83786=%u",
         *(const volatile uint32_t *)0xA8D837A4u, *(const volatile uint8_t *)0xA8E07366u,
         *(const volatile uint16_t *)0xA8D83784u, *(const volatile uint16_t *)0xA8D83786u);
    LOGI("hw", "fw battery [%s]: capacity %u%%%s; adc conv %llu; in: %d mV chg %d temp %d.%d C", why, *cap, buf,
         (unsigned long long)adc_conversions(), hw.cur_mv,
         hw.cur_chg, hw.cur_temp / 10, abs(hw.cur_temp % 10));
}

/* make the firmware run its capacity update (stub below) at its next 1-s supervision tick, from its own task */
static void pwcs_kick(void)
{
    volatile uint16_t *per = (volatile uint16_t *)PWCS_PERIOD, *cnt = (volatile uint16_t *)PWCS_COUNTER;
    /* only in the supervision state 0: in other states the same u16 is their own timer — in state 5 ("battery
     * empty") it is the 60-s switch-off countdown, and setting it to the period made EL71 power off within ~1 s
     * (PC: --hw mv=3400,pct=1 -> PowerOff at 26.7 s, the first kick after boot, instead of 60 s later) */
    if (*(volatile uint8_t *)(PWCS_STATE + 1) != 0) return;
    if (*per && *per <= 600 && *cnt < *per) *cnt = *per;
}

static void pwcs_log(int lvl, const char *why)
{
    volatile uint8_t *st = (volatile uint8_t *)PWCS_STATE;
    log_msg(lvl, "hw", "PWCS %s: state %u/%u counter %u period %u, voltage estimate %u mV (cut-off %u/%u), capacity %u %%, "
         "off-flag %u; Nokia %d %% charger %d, ADC %d mV", why, st[0], st[1], *(volatile uint16_t *)PWCS_COUNTER,
         *(volatile uint16_t *)PWCS_PERIOD, *(volatile uint16_t *)PWCS_VEST, *(volatile uint16_t *)PWCS_CUTOFF,
         *(volatile uint16_t *)(PWCS_CUTOFF + 2), *(volatile uint16_t *)0xA8D83788u,
         *(volatile uint32_t *)PWCS_OFF_FLAG, hw.cur_pct, hw.cur_chg, hw.cur_mv);
}

/* The Nokia battery is the truth: EL71's "battery empty" countdown (state 5, power-off after 60 s) may only run
 * when the Nokia itself is nearly empty and not charging.  Any other entry comes from our models (battery voltage
 * estimate built from boot-time ADC values, charger model) and is cancelled here before its 60 s run out: the
 * state machine goes back to the supervision state 0 with a fresh counter (same as after a capacity update). */
static void pwcs_guard(void)
{
    static int warned_off;
    volatile uint8_t *st = (volatile uint8_t *)PWCS_STATE;
    if (*(volatile uint32_t *)PWCS_OFF_FLAG && !warned_off) {      /* too late to stop: at least say why */
        warned_off = 1;
        pwcs_log(LOG_WARN, "battery switch-off requested by the firmware");
    }
    if (st[1] != PWCS_ST_EMPTY && st[0] != PWCS_ST_EMPTY) return;
    int pct = hw.o_pct >= 0 ? hw.o_pct : hw.cur_pct;
    if (pct >= 0 && pct <= EMPTY_PCT && hw.cur_chg <= 0) {
        static int logged;
        if (!logged++) pwcs_log(LOG_WARN, "battery-empty countdown allowed (the Nokia is empty too)");
        return;
    }
    if (hw.n_empty_cancel++ < 3 || hw.n_empty_cancel % 100 == 0)
        pwcs_log(LOG_WARN, "battery-empty countdown from the model cancelled");
    st[0] = 0;
    st[1] = 0;
    *(volatile uint16_t *)PWCS_COUNTER = 0;
}

static void apply(void *o)
{
    static int sec, qt;
    (void)o;
    int new_sec = ++qt % (1000 / APPLY_MS) == 0;
    if (new_sec) sec++;
    if (hw.sweep && new_sec) {            /* debug: 100 -> 0 % in 10 % steps, 40 s each, then charger on/off */
        int step = sec / 40;
        hw.o_pct = step <= 10 ? 100 - step * 10 : 50;
        hw.o_chg = step == 11 || step == 12;
        if (sec % 40 == 0) hw.gen++;
    }
    if (hw.gen != hw.applied_gen) {
        hw.applied_gen = hw.gen;
        int pct = hw.o_pct >= 0 ? hw.o_pct : hw.pct;
        int mv = hw.o_mv >= 0 ? hw.o_mv : BOOT_MV;
        int chg = hw.o_chg >= 0 ? hw.o_chg : hw.chg;
        int temp = hw.o_temp > -1000 ? hw.o_temp : hw.temp;
        if (mv != hw.cur_mv) adc_set_input(1, ADC_IN_DIVIDER, 330000, 220000, (uint32_t)mv);
        if (temp != hw.cur_temp) adc_set_input(0, ADC_IN_RESISTOR, ntc_ohm(temp), 0, 0);
        if (mv != hw.cur_mv || temp != hw.cur_temp || pct != hw.cur_pct || (chg != hw.cur_chg && sec >= BOOT_S))
            LOGI("hw", "battery -> %d %% = %d mV, %d.%d C, charger %d", pct, mv, temp / 10, abs(temp % 10), chg);
        if (pct != hw.cur_pct && hw.cur_pct >= 0 && sec >= BOOT_S) hw.kick_pending = 8;
        hw.cur_mv = mv;
        hw.cur_temp = temp;
        hw.cur_pct = pct;
        if (chg != hw.cur_chg && sec < BOOT_S) hw.gen--;    /* retry: PASIC IRQ handler not up yet */
        else if (chg != hw.cur_chg) {
            int first = hw.cur_chg < 0;
            hw.cur_chg = chg;
            if (!first || chg) charger_event(chg);
            hw.chg_change_ns = host_now_ns();
            hw.kick_pending = 8;                            /* icon now, not at the next 60-s update */
        }
    }
    if (hw.kick_pending > 0) { hw.kick_pending--; pwcs_kick(); }   /* cleared by the stub when it ran */
    pwcs_guard();
    if (hw.dump && new_sec && sec % 10 == 0) dump_fw("periodic");
}

/* ---------- PWCS capacity update (HLE, patches/hle.tsv slot 265 at A01A86C8) ----------
 * A01A86C8 = the firmware's periodic capacity update: est = A01A85D0(); A8D8378E = est; A8D8378A = min(...);
 * A8D83788 (GetAkkuCapacity) = A01A8598(min); tail call A01A903C (level/icon from capacity + charger state
 * A8D837A4/A8E07366, UI notification only when the icon changes).  The runner's firmware never re-measures the
 * battery after boot, so with --hw sys the stub puts the Nokia level (clamped to >= 6 %: level 0 would make
 * EL71 switch itself off — KaiOS handles the real low battery) and charger state there and jumps to A01A903C.
 * Without --hw sys it replays the original exactly: push {r3,lr}; bl A01A85D0 returning into A01A86D0. */
static void pwcs_update_capacity(cpu_regs_t *r)
{
    hw.kick_pending = 0;
    if (!hwlink_opt || hw.cur_pct < 0 || !(hw.o_pct >= 0 || (hw.sys && hw.sys_ok))) {
        uint32_t sp = r->r[13] - 8;
        *(volatile uint32_t *)(uintptr_t)sp = r->r[3];
        *(volatile uint32_t *)(uintptr_t)(sp + 4) = r->r[14];
        r->r[13] = sp;
        r->r[14] = 0xA01A86D0u;
        r->r[15] = 0xA01A85D0u;
        return;
    }
    /* EL71 level 0 (capacity <= 5) = its low-battery warning (A01A903C -> A01A8EF8(1) -> MMI msg 0x6160).  Only
     * when the Nokia is really below 5 %; never 0.  Switch-off is decided on the ADC voltage, which stays 4.19 V. */
    int want = hw.cur_pct < 5 ? (hw.cur_pct < 2 ? 2 : hw.cur_pct) : hw.cur_pct < 6 ? 6 : hw.cur_pct > 100 ? 100 : hw.cur_pct;
    int chg = hw.cur_chg > 0;
    volatile uint16_t *cap = (volatile uint16_t *)0xA8D83788u;
    volatile uint32_t *chgflag = (volatile uint32_t *)0xA8D837A4u;
    volatile uint8_t *chgstate = (volatile uint8_t *)0xA8E07366u;
    if (*cap != want || (*chgflag != 0) != chg) {
        uint64_t now = host_now_ns();
        LOGI("hw", "fw capacity %u -> %d %%, charger %u -> %d (lr %08x%s%llu ms after the charger change)", *cap, want,
             *chgflag, chg, r->r[14], "; ", hw.chg_change_ns ? (unsigned long long)((now - hw.chg_change_ns) / 1000000) : 0ull);
    }
    *cap = (uint16_t)want;
    if (chg) { *chgflag = 1; *chgstate = 2; }     /* state 2: icon 101/102 (charging, < / >= 80 %) */
    else if (*chgflag) { *chgflag = 0; *chgstate = 0; }
    hw.n_cap_updates++;
    r->r[15] = 0xA01A903Cu;                        /* tail call, lr = caller */
}
HLE_STUB("PWCS_UpdateCapacity", pwcs_update_capacity, 0);

/* firmware PMIC writes (thread F): vibra; chained with the fb backlight hook */
static void pmic_hook(uint8_t reg, uint8_t val)
{
    if (hw.prev_hook) hw.prev_hook(reg, val);
    if (reg == PM_VIBRA) {
        int v = val & 0x7F;
        if (v != hw.vib_want) {
            LOGI("hw", "vibra %d", v);
            hw.vib_want = v;
            hw.n_vib += v != 0;
            if (hw.wakefd[1] >= 0) { char c = 1; ssize_t r = write(hw.wakefd[1], &c, 1); (void)r; }
        }
    } else if (reg == PM_IRQ_MASK_1 && hw.cur_chg >= 0) pmic_irq_update();
}

/* ---------- thread hw ---------- */
/* strict sysfs integer: optional sign, digits, optional trailing whitespace; anything else (empty / EAGAIN /
 * partial read / text) is a failed read and the caller keeps its last good value.  raw: the text read (log). */
static int read_int(const char *path, int *out, char *raw, size_t rawsz)
{
    char b[64];
    if (raw && rawsz) raw[0] = 0;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = read(fd, b, sizeof b - 1);
    int err = errno;
    close(fd);
    if (n < 0) { if (raw && rawsz) snprintf(raw, rawsz, "<read error %d>", err); return -1; }
    b[n] = 0;
    if (raw && rawsz) { snprintf(raw, rawsz, "%s", b); char *nl = strchr(raw, '\n'); if (nl) *nl = 0; }
    char *e;
    errno = 0;
    long v = strtol(b, &e, 10);
    if (e == b || errno) return -1;
    while (*e == ' ' || *e == '\n' || *e == '\t' || *e == '\r') e++;
    if (*e || v < -1000000 || v > 1000000) return -1;
    *out = (int)v;
    return 0;
}

static int write_str(const char *path, const char *s)
{
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = write(fd, s, strlen(s));
    close(fd);
    return n == (ssize_t)strlen(s) ? 0 : -1;
}

static int read_ps(const char *rel, int *out, char *raw, size_t rawsz)
{
    char path[512];
    snprintf(path, sizeof path, "%s%s", hw.root, rel);
    return read_int(path, out, raw, rawsz);
}

static int read_online(void)
{
    int v, chg = 0;
    if (read_ps("usb/online", &v, NULL, 0) == 0 && v == 1) chg = 1;
    if (read_ps("ac/online", &v, NULL, 0) == 0 && v == 1) chg = 1;
    return chg;
}

/* Sanitised Nokia battery state (the user's rule: the Nokia battery is the truth, but one odd sysfs sample must
 * never reach EL71).  capacity: integer 0..100, else ignored; a sudden fall to <= 5 % from > 15 % (or any drop of
 * more than 30 points) must be confirmed by a second read 2 s later; temp (0.1 C): -200..800, else ignored.
 * Ignored samples keep the last good value and are logged with their raw text. */
#define CAP_CONFIRM_MS 2000
static int sane_capacity(int v, const char *raw)
{
    static int pending = -1;
    if (v < 0 || v > 100) {
        LOGW("hw", "sysfs battery/capacity '%s' out of range: ignored, keeping %d %%", raw, hw.pct);
        return 0;
    }
    int big_fall = hw.sys_ok && ((v <= 5 && hw.pct > 15) || hw.pct - v > 30);
    if (big_fall && pending != v) {
        LOGW("hw", "sysfs battery/capacity '%s' (was %d %%): implausible fall, re-reading before use", raw, hw.pct);
        pending = v;
        return -1;                                 /* caller re-reads after CAP_CONFIRM_MS */
    }
    if (big_fall) LOGW("hw", "sysfs battery/capacity %d %% confirmed by a second read", v);
    pending = -1;
    hw.pct = v;
    hw.sys_ok = 1;
    return 0;
}

static void read_battery(void)
{
    int v;
    char raw[64];
    static int logged;
    for (int tries = 0; tries < 2; tries++) {
        if (read_ps("battery/capacity", &v, raw, sizeof raw) != 0) {
            if (raw[0] || !logged) LOGW("hw", "sysfs battery/capacity unreadable ('%s'): keeping %d %%", raw, hw.pct);
            break;
        }
        if (sane_capacity(v, raw) == 0) break;
        if (tries == 0) { struct timespec ts = { CAP_CONFIRM_MS / 1000, 0 }; nanosleep(&ts, NULL); }
    }
    if (read_ps("battery/temp", &v, raw, sizeof raw) == 0) {
        if (v >= -200 && v <= 800) hw.temp = v;
        else LOGW("hw", "sysfs battery/temp '%s' implausible: ignored, keeping %d.%d C", raw, hw.temp / 10,
                  abs(hw.temp % 10));
    } else if (raw[0]) LOGW("hw", "sysfs battery/temp unreadable ('%s')", raw);
    hw.chg = read_online();
    if (!logged++) LOGI("hw", "sysfs %s: battery/capacity %s %d %%, temp %d, usb|ac online %d", hw.root,
                        hw.sys_ok ? "ok" : "UNREADABLE", hw.pct, hw.temp, hw.chg);
    __atomic_add_fetch(&hw.gen, 1, __ATOMIC_RELEASE);
}

static int no_vibra(void)
{
    return access(NO_VIBRA_FLAG, F_OK) == 0 || access(NO_VIBRA_FLAG2, F_OK) == 0;
}

static void vib_apply(void)
{
    int v = hw.vib_want;
    if (v == hw.vib_set) return;
    if (no_vibra()) {                     /* user flag: the vibrator is never written */
        if (v) LOGI("hw", "vibra %d ignored (NO_VIBRA flag)", v);
        hw.vib_set = v;
        return;
    }
    int on = v > 0;
    int ok;
    if (on) ok = !write_str(VIB_DIR "duration", "10000") && !write_str(VIB_DIR "activate", "1");
    else ok = !write_str(VIB_DIR "activate", "0");
    if (!ok) LOGW("hw", "vibrator %s: %s", on ? "on" : "off", strerror(errno));
    hw.vib_set = v;
}

static void *hw_thread(void *arg)
{
    uint64_t next = 0;
    for (;;) {
        uint64_t now = host_now_ns();
        if (hw.sys && now >= next) { read_battery(); next = now + (uint64_t)hw.period_s * 1000000000ull; }
        else if (hw.sys) {                                     /* cheap: two small sysfs reads */
            int c = read_online();
            if (c != hw.chg) {
                LOGI("hw", "sysfs: charger %s", c ? "plugged" : "unplugged");
                pm_activity("charger");          /* dev/pm.c: stay up until EL71 has shown it */
                read_battery();                                /* level too, it often jumps with the charger */
            }
        }
        int to = hw.sys ? (int)((next - now) / 1000000u) + 1 : -1;
        if (hw.sys && to > CHG_POLL_MS) to = CHG_POLL_MS;
        if (hw.vib_set > 0 && to > 1000) to = 1000;           /* re-arm the 10 s vibrator timeout */
        struct pollfd p = { hw.wakefd[0], POLLIN, 0 };
        if (poll(&p, 1, to) > 0) { char b[16]; ssize_t r = read(hw.wakefd[0], b, sizeof b); (void)r; }
        if (hw.sys) {
            static uint64_t armed;
            if (hw.vib_set > 0 && host_now_ns() - armed > 5000000000ull) { hw.vib_set = -1; }
            int before = hw.vib_set;
            vib_apply();
            if (before != hw.vib_set && hw.vib_set > 0) armed = host_now_ns();
        }
    }
    return NULL;
}

static void hw_fini(void)
{
    if (hw.sys && hw.vib_set > 0 && !no_vibra()) write_str(VIB_DIR "activate", "0");
    LOGI("hw", "%llu vibra starts, %llu charger events, %llu capacity updates, %llu battery-empty countdowns cancelled; "
         "battery in: %d %%, %d mV, charger %d", (unsigned long long)hw.n_vib, (unsigned long long)hw.n_chg_events,
         (unsigned long long)hw.n_cap_updates, (unsigned long long)hw.n_empty_cancel, hw.cur_pct, hw.cur_mv, hw.cur_chg);
    pwcs_log(LOG_INFO, "at exit");
    if (hw.dump) dump_fw("exit");
}

/* ---------- options / init ---------- */
static void parse(const char *s)
{
    char *dup = strdup(s), *save = NULL;
    for (char *t = strtok_r(dup, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
        if (!strcmp(t, "sys")) hw.sys = 1;
        else if (!strcmp(t, "dump")) hw.dump = 1;
        else if (!strcmp(t, "sweep")) { hw.sweep = 1; hw.dump = 1; }
        else if (!strncmp(t, "pct=", 4)) hw.o_pct = atoi(t + 4);
        else if (!strncmp(t, "mv=", 3)) hw.o_mv = atoi(t + 3);
        else if (!strncmp(t, "chg=", 4)) hw.o_chg = atoi(t + 4);
        else if (!strncmp(t, "temp=", 5)) hw.o_temp = atoi(t + 5) * 10;
        else if (!strncmp(t, "root=", 5)) {
            size_t n = strlen(t + 5);
            char *r = malloc(n + 2);
            memcpy(r, t + 5, n + 1);
            if (n && r[n - 1] != '/') strcat(r, "/");
            hw.root = r;
        }
        else if (!strncmp(t, "period=", 7)) hw.period_s = atoi(t + 7) > 0 ? atoi(t + 7) : 30;
        else if (!strncmp(t, "flash=", 6) || !strcmp(t, "noflash")) { }   /* dev/flashled.c */
        else die("--hw: unknown item '%s' (sys, root=DIR, pct=N, mv=N, chg=0|1, temp=C, period=S, dump, sweep, "
                 "flash=PATH, noflash)", t);
    }
    free(dup);
}

static volatile int gpio_ready;

static int hwlink_init(void)
{
    gpio_ready = 1;                    /* GPIO model is up (prio 120 > gpio): slider pin is meaningful */
    if (!hwlink_opt) return 0;
    parse(hwlink_opt);
    hw.pct = 100; hw.temp = 250; hw.chg = 0;
    if (hw.sys) read_battery();
    hw.gen++;
    hw.cur_mv = 3700; hw.cur_temp = 250;
    hw.ht = htimer_new("hwlink", apply, NULL);
    hw.prev_hook = pmic_write_hook;
    pmic_write_hook = pmic_hook;
    hw.prev_rd_hook = pmic_read_hook;
    pmic_read_hook = pmic_rd_hook;
    if (pipe2(hw.wakefd, O_CLOEXEC | O_NONBLOCK)) die("hw: pipe: %s", strerror(errno));
    apply(NULL);                       /* boot values before the guest's first ADC conversion */
    htimer_periodic(hw.ht, APPLY_MS * 1000000ull);
    at_exit_hook(hw_fini);
    if (ipc_spawn("hw", hw_thread, NULL)) die("hw: cannot start thread");
    LOGI("hw", "hwlink: %s; battery %d %% charger %d temp %d.%d C, refresh %d s", hwlink_opt,
         hw.o_pct >= 0 ? hw.o_pct : hw.pct, hw.o_chg >= 0 ? hw.o_chg : hw.chg, hw.temp / 10, abs(hw.temp % 10),
         hw.period_s);
    return 0;
}

int hwlink_slider_closed(void) { return gpio_ready && gpio_slider_closed(); }

EL71_DEVICE(hwlink, .init = hwlink_init, .prio = 120);
