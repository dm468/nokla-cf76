/* sublcd.h — the Nokia 2780's OUTER display while EL71 runs (src/sublcd.c).  Active with --fb (EL71 mode; never in
 * --bootmode).  EL71_SUBLCD selects the mode:
 *   mirror (default; also "" / 1)  the EL71's OWN screen while the flip (= EL71 slider) is closed: the 240x320 frame
 *              scaled 2:1 (exact 2x2 box average) to 120x160, 4-pixel black bars left/right, pushed when the frame
 *              changes, <= EL71_SUBLCD_FPS (15) per second (FBIOPAN_DISPLAY, double buffer).  Lit for
 *              EL71_SUBLCD_SEC (10) s after the flip closes, then backlight 0 + FBIOBLANK powerdown (own timer, like
 *              the status screen); any key reaching evdev while closed (side/volume...; it also goes to the EL71,
 *              whose slider-closed keylock is untouched) lights it again for the same time.  Flip open -> off.
 *   status     the runner's own status screen (below).
 *   0 / off    the outer display is not touched (dark; KaiOS gets it back at exit).
 * el71.sh: file /data/local/el71n/SUBLCD_STATUS -> status, NO_SUBLCD -> 0.
 * Status screen:
 *   content    big clock HH:MM + date in the EL71's own time zone (= its main screen; the Nokia kernel clock is
 *              UTC and KaiOS has no zone; TZ in the environment overrides), battery % + charging
 *              (/sys/class/power_supply, as hwlink), Bluetooth icon (EL71's BT bridge dev/btuart.c: on / link
 *              connected, dots = link), "EL71" label
 *   behaviour  flip closed -> screen on for EL71_SUBLCD_SEC (10) s, then backlight 0 + FBIOBLANK powerdown; a key
 *              event while closed (side/volume keys reach evdev) or a charger plug/unplug wakes it for the same
 *              time; flip open -> off.  Redraw at the minute and on battery/charger/BT change while lit.
 *   thread     poll() on a wake pipe (evdev keys/flip); 1 s timeout while the flip is closed (charger, and
 *              battery/BT/minute while lit), 2 s while open (slider pin only).
 * Both modes:
 *   device     /dev/graphics/fb1 (mdssfb 128x160 RGB565, double-buffered 128x320; EL71_SUBLCD_DEV)
 *   backlight  /sys/class/leds/sublcd-backlight/brightness (level EL71_SUBLCD_BL, default from max_brightness)
 *   power      outer panel on only after fb0 is closed, fb0 reopened only after it is off (fb.h fb_outer_begin)
 *   exit       backlight back to its start value, panel left powered down as KaiOS leaves it when the flip is open.
 * EL71_SUBLCD_ROT 0|90|180|270, EL71_SUBLCD_SEC, EL71_SUBLCD_BL (brightness when on), EL71_SUBLCD_DEV,
 * EL71_SUBLCD_BLPATH, EL71_SUBLCD_FPS. */
#pragma once
#include <stdint.h>

#define SUBLCD_W 128
#define SUBLCD_H 160

typedef struct {
    int known;                /* time zone known (else the clock shows --:--) */
    int hour, min;            /* local time */
    int wday, mday, mon;      /* 0=Sunday, 1..31, 0..11 */
    int batt;                 /* 0..100, -1 = unknown */
    int chg;                  /* charger online */
    int bt;                   /* 0 off, 1 on, 2 link connected */
} sublcd_info_t;

/* draw the status screen into buf (SUBLCD_W x SUBLCD_H RGB565, row-major); pure function (tests) */
void sublcd_render(uint16_t *buf, const sublcd_info_t *in);
/* text width in pixels for the small / big font (tests, layout) */
int sublcd_text_width(int big, const char *utf8);

/* EL71 frame (240x320 RGB565, stride 240) -> buf (SUBLCD_W x SUBLCD_H): 2x2 average, centred; pure (tests) */
void sublcd_scale_el71(uint16_t *buf, const uint16_t *el71);

void sublcd_init(void);           /* main.c after evdev_init(), only with --fb */
void sublcd_key(void);            /* evdev: a key went down (any device; status mode wakes) */
void sublcd_flip(int closed);     /* evdev: hall sensor */
void sublcd_ring(int on);         /* GSM: incoming call rings (stays lit) / stopped */
void sublcd_sms(void);            /* GSM: incoming SMS (wakes like a key) */

/* the EL71's own time-zone shift (its Settings; the Nokia kernel clock is UTC): 0 and *min = minutes east of UTC,
 * -1 not known yet.  Thread F (reads EL71 RAM).  Also used by dev/rsvc_ovl.c for file names. */
#include <time.h>
int fw_tz_shift(time_t now, int *min);
