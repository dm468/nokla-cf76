/* test_fb.c — M2-T4 fb backend: PMIC light registers -> backlight value (the device part needs a real fb0). */
#include "test.h"
#include "fb.h"

TEST(fb_backlight_map)
{
    CHECK_EQ(fb_bl_from_pmic(0x3e, 0x40, 210), 168);   /* firmware boot level 0x40 -> the user's KaiOS value */
    CHECK_EQ(fb_bl_from_pmic(0x3e, 80, 210), 210);     /* full PWM */
    CHECK_EQ(fb_bl_from_pmic(0x3e, 0x7f, 255), 255);   /* out of range level clamps to 80 */
    CHECK_EQ(fb_bl_from_pmic(0x3a, 0x00, 210), 0);     /* faded out */
    CHECK_EQ(fb_bl_from_pmic(0x3a, 0x01, 210), 3);
    CHECK_EQ(fb_bl_from_pmic(0x3a, 0x01, 20), 1);      /* any level > 0 stays visible */
    CHECK_EQ(fb_bl_from_pmic(0x1e, 0x40, 210), 0);     /* master off */
    CHECK_EQ(fb_bl_from_pmic(0x36, 0x40, 210), 0);     /* PWM1 off */
}

TEST(fb_backlight_pad_hold)
{
    const uint64_t S = 1000000000ull, hold = 30 * S;
    CHECK_EQ(fb_bl_effective(168, 168, 100 * S, 0, hold), 168);            /* no pad input: the firmware's level */
    CHECK_EQ(fb_bl_effective(0, 168, 100 * S, 0, hold), 0);
    CHECK_EQ(fb_bl_effective(0, 168, 100 * S, 90 * S, hold), 168);         /* off, pad used 10 s ago: stays lit */
    CHECK_EQ(fb_bl_effective(30, 168, 100 * S, 90 * S, hold), 168);        /* dimmed: full level */
    CHECK_EQ(fb_bl_effective(0, 168, 100 * S, 60 * S, hold), 0);           /* 40 s ago: the firmware decides */
    CHECK_EQ(fb_bl_effective(210, 168, 100 * S, 90 * S, hold), 210);      /* brighter wanted: brighter */
    CHECK_EQ(fb_bl_effective(0, 168, 100 * S, 90 * S, 0), 0);              /* EL71_PAD_LIGHT_S=0: off */
}
