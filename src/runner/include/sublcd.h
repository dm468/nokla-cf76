/* sublcd.h — our own status screen on the Nokia 2780's OUTER display while EL71 runs (src/sublcd.c).
 * The EL71 has no outer screen: this is a runner feature, not firmware output.  Active with --fb (EL71 mode;
 * never in --bootmode) unless EL71_SUBLCD=0.
 *   device     /dev/graphics/fb1 (mdssfb 128x160 RGB565, double-buffered 128x320; EL71_SUBLCD_DEV)
 *   backlight  /sys/class/leds/sublcd-backlight/brightness (level EL71_SUBLCD_BL, default from max_brightness)
 *   content    big clock HH:MM + date in the EL71's own time zone (= its main screen; the Nokia kernel clock is
 *              UTC and KaiOS has no zone; TZ in the environment overrides), battery % + charging
 *              (/sys/class/power_supply, as hwlink), Bluetooth icon (EL71's BT bridge dev/btuart.c: on / link
 *              connected, dots = link), "EL71" label
 *   behaviour  flip closed -> screen on for EL71_SUBLCD_SEC (10) s, then backlight 0 + FBIOBLANK powerdown; a key
 *              event while closed (side/volume keys reach evdev) or a charger plug/unplug wakes it for the same
 *              time; flip open -> off.  Redraw at the minute and on battery/charger/BT change while lit.
 *   exit       backlight back to its start value, panel left powered down as KaiOS leaves it when the flip is open.
 * Thread "sublcd": poll() on a wake pipe (evdev keys/flip); 1 s timeout while the flip is closed (charger, and
 * battery/BT/minute while lit), 2 s while open (slider pin only).  EL71_SUBLCD_ROT 0|90|180|270, EL71_SUBLCD_SEC,
 * EL71_SUBLCD_BL (brightness when on), EL71_SUBLCD_DEV, EL71_SUBLCD_BLPATH. */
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

void sublcd_init(void);           /* main.c after evdev_init(), only with --fb */
void sublcd_key(void);            /* evdev: a key went down (any device) */
void sublcd_flip(int closed);     /* evdev: hall sensor */
