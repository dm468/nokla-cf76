/* flashled.h — EL71 camera flash / torch LED -> Nokia 2780 flashlight LED (src/dev/flashled.c).
 * The EL71 firmware lights its LED only through GPIO pin 63 (DSPIN1 = LED_FL_EN, manual output, 1 = lit; driver
 * A0521658, PIN register 0x700 / 0x500).  Torch: hold the camera (side) key in idle, the same again = off.  Camera
 * flash (Options -> Flash -> On/Automatic): 13 ms red-eye pre-flash + 500 ms flash per photo.
 * Enabled by --hw sys (the Nokia: /sys/class/leds/flashlight/brightness, value = its max_brightness) or by
 * --hw flash=PATH (any file, PC tests); --hw noflash = model only.  Writes run on thread "flash"; the LED is
 * switched off at every runner exit (exit hooks: quit, signals, crashes, die) and on a guest reset.
 * Never written while /data/local/el71n/NO_FLASHLIGHT (or /data/local/tmp/el71n/NO_FLASHLIGHT) exists. */
#pragma once
#include "el71.h"

#define FLASHLED_SYSFS "/sys/class/leds/flashlight/brightness"

int  flashled_enable(const char *path);   /* start mirroring to PATH (brightness file); 0 = ok */
int  flashled_guest_on(void);             /* LED state the firmware drives (0/1) */
int  flashled_host_value(void);           /* last value written to PATH, -1 = none yet */
void flashled_sync(void);                 /* wait until the writer thread caught up (tests) */
void flashled_off_now(void);              /* exit path: synchronous "0" if anything was ever lit */
uint64_t flashled_count_on(void);         /* guest off -> on switches */
/* camera flash photo: the firmware lights the LED ~0.3 s around the flash frame (GPTU0 T2B, dev/gptu.c), the Nokia
 * camgrab still takes longer -> dev/camera.c holds the Nokia LED on from the still request (if lit then) until the
 * still is received or FLASHLED_STILL_HOLD_NS passed.  Any thread. */
#define FLASHLED_STILL_HOLD_NS 2500000000ull
void flashled_hold_for_still(int on);
