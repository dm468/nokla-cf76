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
