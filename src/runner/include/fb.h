/* fb.h — M2-T4 Linux framebuffer backend (phone: /dev/graphics/fb0 of the Nokia 2780, research/F2-screen.md).
 *
 *  --fb[=DEV]        show the EL71 screen on DEV (default /dev/graphics/fb0).  b2g + composer must be stopped by
 *                    the caller (tools/phone/runh.sh FB=1), the runner only owns the device:
 *                    - DEV is opened once and kept open for the runner lifetime (mdss_spi powers the panel on the
 *                      first open and off on the last close);
 *                    - thread "fb" waits for display_frame_done() snapshots (ipc_snapshot), pushes a frame only if
 *                      its pixels differ from the last pushed one, at most --fb-hz per second (FBIOPAN_DISPLAY is
 *                      synchronous, ~85 ms per full frame, no partial update on this panel);
 *                    - RGB565 240x320 rows are copied into the mmap'ed buffer with the device stride (512 bytes);
 *                      BGR565 (red.offset 0) and a 180 degree rotation (--fb-rot 180) are handled.
 *  --fb-bl PATH      backlight brightness file (default /sys/class/leds/lcd-backlight/brightness, "" = none)
 *  --fb-bl-max N     brightness written for the firmware's full PWM level 80 (default 210, so the firmware's
 *                    usual display level 0x40 gives 168 = the user's KaiOS value).  The level follows the PMIC
 *                    D1094xx light registers (SetIllumination A04BD61C -> light task -> PASIC I2C writes:
 *                    LIGHT_CONTROL 0x14 master/PWM/LED enables, PWM1 0x12): pmic_write_hook.  Until the
 *                    firmware programs the PMIC the backlight is set to the default level (screen at least on).
 *  --fb-bl-min N     backlight floor (default 0 = follow the firmware, which fades the light out ~20 s after the
 *                    last key press; e.g. 40 keeps a dim picture while there is no keyboard input yet)
 *  --fb-hz N         frame push limit (default 10)
 * Stats at exit: "fb  N pushes (avg/max ms), M unchanged frames skipped, backlight changes". */
#pragma once
#include "el71.h"

extern const char *fb_opt_dev;    /* NULL = no fb backend */
extern const char *fb_opt_bl;
extern int fb_opt_bl_max;
extern int fb_opt_bl_min;
extern int fb_opt_hz;
extern int fb_opt_rot;            /* 0 or 180 */

void fb_init(void);               /* main.c after ipc_init(); dies if the device cannot be used */

/* PMIC light registers -> backlight value 0..255 (exposed for tests) */
int fb_bl_from_pmic(uint8_t light_ctl, uint8_t pwm, int bl_max);
