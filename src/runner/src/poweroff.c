/* poweroff.c — M2-L: EL71's own "switch off" ends the runner (exit 0 = EXIT_GUEST_POWEROFF; on the phone the
 * wrapper tools/phone/runh.sh then brings KaiOS back).
 *
 * Firmware path: hold the red key (or menu "Switch off") -> goodbye screen "www.BenQ-Siemens.com" -> display off
 * (JBT6K71 R007 <- 0004) -> panel power-down sequence (R100 ramps down to 0010, then R000 <- 0000: oscillator off)
 * -> ... PASIC_PowerOff (A04FD51C, PMIC reg 0x0E bit 2; dev/pmic.c exits there).  In the runner the PMIC step
 * never comes: the mode manager MODEMAN stays suspended, very likely waiting for the shutdown confirmation of the
 * GSM stack / L1 that only run as stubs (PC, scn/m2l-poweroff.scn: 90 s after the goodbye screen no PowerOff;
 * SwitchPhoneOff A0549F2C and the MODEMAN request A04D21A0 are not on this path either).
 *
 * The panel power-down is the last visible step of the firmware's shutdown, and the firmware does it only there
 * (dimming / backlight off keep the panel powered: R000 stays 0001 from boot on; checked on the PC).  So
 * dev/jbt6k71.c reports control register changes here; R000 <- 0 after it was on arms a watcher that waits until
 * the firmware has stopped writing the flash (no program/erase for POWEROFF_QUIET_MS, at least POWEROFF_MIN_S) and
 * then requests a clean runner exit 0 (exit hooks: flash fdatasync of the working copy).  Hard limit
 * POWEROFF_MAX_S.  A real PMIC PowerOff before that still exits directly (pmic.c).
 * EL71_NO_POWEROFF_EXIT=1 (env) disables it (keeps running with a dark panel, like before). */
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "ipc.h"
#include "flash.h"
#include "timers.h"
#include "sysregs.h"
#include "log.h"

#define POWEROFF_MIN_S     2
#define POWEROFF_QUIET_MS  2000
#define POWEROFF_MAX_S     20
/* The firmware also powers the panel down by itself (display power saving: seen on the PC 143 s / 257 s after boot
 * in runs without any key and without charger; with --hw sys + USB the charger keeps it on).  EL71's real switch-off
 * (hold red / menu "Switch off") reaches the panel power-down ~30 s after the last key (goodbye screen, then the
 * same timer).  So only a power-down within POWEROFF_KEY_WINDOW_S of a key event counts as a switch-off. */
#define POWEROFF_KEY_WINDOW_S 45
extern volatile uint64_t keypad_last_event_ns;      /* dev/keypad.c */

static uint64_t req_ns;
static int panel_on;

static uint64_t flash_writes(void)
{
    flash_stats_t s;
    flash_get_stats(&s);
    return s.programs + s.buffered + s.erases;
}

static void *poweroff_watch(void *arg)
{
    (void)arg;
    uint64_t last = flash_writes(), t_change = host_now_ns();
    for (;;) {
        struct timespec ts = { 0, 250 * 1000000L };
        nanosleep(&ts, NULL);
        uint64_t now = host_now_ns(), w = flash_writes();
        if (w != last) { last = w; t_change = now; }
        double since = (now - req_ns) / 1e9;
        int quiet = now - t_change >= POWEROFF_QUIET_MS * 1000000ull;
        if ((since >= POWEROFF_MIN_S && quiet) || since >= POWEROFF_MAX_S) {
            LOGW("power", "EL71 switched off: %.1f s after the panel power-down, flash %s -> runner exit %d", since,
                 quiet ? "quiet" : "still busy (time limit)", EXIT_GUEST_POWEROFF);
            log_flush();
            ipc_request_exit(EXIT_GUEST_POWEROFF);
            return NULL;
        }
    }
}

/* JBT6K71 control register changes (dev/jbt6k71.c: registers below the RAM address ones; rare: init and off) */
void poweroff_lcd_reg(uint32_t reg, uint16_t v)
{
    LOGD("power", "lcd R%03x <- %04x", reg, v);
    if (reg != 0) return;                       /* R000: oscillator / standby */
    if (v & 1) { panel_on = 1; return; }
    if (!panel_on || req_ns) return;
    panel_on = 0;
    uint64_t now = host_now_ns(), lk = keypad_last_event_ns;
    if (!lk || now - lk > POWEROFF_KEY_WINDOW_S * 1000000000ull) {
        if (!lk) LOGI("power", "panel powered down without any key since start: display power saving, not a switch-off");
        else LOGI("power", "panel powered down %.0f s after the last key: display power saving, not a switch-off",
                  (now - lk) / 1e9);
        return;
    }
    if (getenv("EL71_NO_POWEROFF_EXIT")) { LOGW("power", "panel powered down (EL71 switched off); no exit (env)"); return; }
    req_ns = host_now_ns();
    if (!req_ns) req_ns = 1;
    LOGW("power", "panel powered down by the firmware: EL71 switched off, runner exit when the flash is quiet");
    if (ipc_spawn("poweroff", poweroff_watch, NULL)) {
        LOGE("power", "cannot start the power-off watcher: exit now");
        ipc_request_exit(EXIT_GUEST_POWEROFF);
    }
}
