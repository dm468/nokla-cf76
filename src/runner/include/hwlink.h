/* hwlink.h — battery + hardware extras (src/dev/hwlink.c): Nokia 2780 state -> EL71 models.
 *  --hw LIST   comma list:  sys        read /sys/class/power_supply (battery capacity/temp, usb/ac online) every
 *                                      period and drive the Nokia vibrator from the EL71 vibra (PMIC reg 0x47)
 *                           pct=N      battery level override (0..100 %; mapped to the EL71 voltage curve)
 *                           mv=N       battery voltage override (mV at the ADC M1 divider input)
 *                           chg=0|1    charger override        temp=C   battery temperature override
 *                           period=S   capacity/temp refresh (default 30; charger online is polled every 0.5 s)
 *                           root=DIR   power_supply dir instead of /sys/class/power_supply (PC tests: fake files)
 *                           dump       log the firmware battery state every 10 s
 *                           sweep      debug: pct 100..0 in 40 s steps, then charger on/off (with dump)
 *                           flash=PATH EL71 flash/torch LED -> PATH instead of the Nokia flashlight (flashled.h;
 *                                      with sys the default is /sys/class/leds/flashlight/brightness)
 *                           noflash    EL71 flash/torch LED: model only, the Nokia LED is never written
 *              Vibrator: never written while /data/local/el71n/NO_VIBRA (or /data/local/tmp/el71n/NO_VIBRA) exists.
 *              Without --hw the board defaults stay (3.7 V, 25 C, no charger) — PC tests are unchanged. */
#pragma once
#include "el71.h"

extern const char *hwlink_opt;
int hwlink_mv_for_pct(int pct);
int hwlink_slider_closed(void);       /* EL71 slider pin (flip) closed; any thread (racy read is fine) */
