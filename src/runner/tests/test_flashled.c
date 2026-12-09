/* tests/test_flashled.c — EL71 flash / torch LED (dev/flashled.c): firmware GPIO pin 63 (LED_FL_EN) writes, as the
 * light driver A0521658 / A0521CD8 does them, -> brightness file (a temp file standing in for
 * /sys/class/leds/flashlight/brightness) through thread "flash"; exit path switches it off.
 * Run: make test TESTS=flashled */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <time.h>
#include "test.h"
#include "decode.h"
#include "cpu_regs.h"
#include "sysregs.h"
#include "flashled.h"
#include "irq.h"
#include "timers.h"

#define PIN(n) (PMB8876_GPIO_BASE + GPIO_PIN0 + 4 * (n))

static void W(uint32_t a, uint32_t v) { CHECK(bus_write(a, 4, v)); }

static int file_val(const char *p)
{
    char b[32] = { 0 };
    FILE *f = fopen(p, "r");
    if (!f) return -2;
    size_t n = fread(b, 1, sizeof b - 1, f);
    fclose(f);
    if (!n) return -1;
    return atoi(b);
}

static void put(const char *p, const char *s)
{
    FILE *f = fopen(p, "w");
    if (f) { fputs(s, f); fclose(f); }
}

TEST(flashled_gpio_to_file)
{
    char dir[] = "/tmp/el71-flashled-XXXXXX";
    CHECK(mkdtemp(dir) != NULL);
    char br[128], mx[128];
    snprintf(br, sizeof br, "%s/brightness", dir);
    snprintf(mx, sizeof mx, "%s/max_brightness", dir);
    put(br, "7\n");                        /* stale value: enable() parks the LED at 0 */
    put(mx, "255\n");                      /* on value = max_brightness ("0" over "255" must not leave "055") */

    /* model only before enable: the guest state follows the pin, nothing is written */
    W(PIN(GPIO_PIN_LED_FL_EN), 0x500);     /* boot: manual, out, low */
    CHECK_EQ(flashled_guest_on(), 0);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x700);     /* torch on (A0521658) */
    CHECK_EQ(flashled_guest_on(), 1);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x500);
    CHECK_EQ(flashled_guest_on(), 0);
    CHECK_EQ(flashled_host_value(), -1);
    CHECK_EQ(file_val(br), 7);

    CHECK_EQ(flashled_enable(br), 0);
    flashled_sync();
    CHECK_EQ(file_val(br), 0);
    CHECK_EQ(flashled_host_value(), 0);

    uint64_t n0 = flashled_count_on();
    W(PIN(GPIO_PIN_LED_FL_EN), 0x700);     /* on */
    flashled_sync();
    CHECK_EQ(flashled_guest_on(), 1);
    CHECK_EQ(file_val(br), 255);
    CHECK_EQ(flashled_count_on(), n0 + 1);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x700);     /* same level again: no new switch */
    CHECK_EQ(flashled_count_on(), n0 + 1);
    W(PIN(GPIO_PIN_LED_FL_EN), 0xD00);     /* Flashlight_Timer expiry A0521CD8: manual, out, low (+ bit 11) */
    flashled_sync();
    CHECK_EQ(flashled_guest_on(), 0);
    CHECK_EQ(file_val(br), 0);

    /* camera flash: 13 ms pre-flash + main flash; the other flash pins are ALT outputs and never light it */
    W(PIN(GPIO_PIN_LED_FL_TRIG), 0x50);
    W(PIN(GPIO_PIN_LED_FL_OFF), 0x10);
    W(PIN(GPIO_PIN_LED_FL_TRIG), GPIO_PS_MANUAL | GPIO_DIR_OUT | GPIO_DATA_HIGH);
    flashled_sync();
    CHECK_EQ(flashled_guest_on(), 0);
    W(PIN(GPIO_PIN_LED_FL_TRIG), 0x50);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x700);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x500);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x700);
    flashled_sync();
    CHECK_EQ(file_val(br), 255);
    CHECK_EQ(flashled_count_on(), n0 + 3);

    /* flash photo: the still is requested while lit -> the Nokia LED stays on after the guest's flash ends, until
     * the still arrives (dev/camera.c) */
    flashled_hold_for_still(1);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x500);
    flashled_sync();
    CHECK_EQ(flashled_guest_on(), 0);
    CHECK_EQ(file_val(br), 255);
    flashled_hold_for_still(0);                /* still received */
    flashled_sync();
    CHECK_EQ(file_val(br), 0);
    flashled_hold_for_still(1);                /* still without flash: no hold */
    flashled_sync();
    CHECK_EQ(file_val(br), 0);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x700);
    flashled_sync();
    CHECK_EQ(file_val(br), 255);

    /* exit path (dev fini / exit hooks on quit, signals, crash): synchronous off */
    flashled_off_now();
    CHECK_EQ(file_val(br), 0);
    CHECK_EQ(flashled_host_value(), 0);
    /* after stop nothing lights it again */
    W(PIN(GPIO_PIN_LED_FL_EN), 0x500);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x700);
    flashled_off_now();
    CHECK_EQ(file_val(br), 0);
    W(PIN(GPIO_PIN_LED_FL_EN), 0x500);

    unlink(br);
    unlink(mx);
    rmdir(dir);
}

/* camera flash photo sync (dev/gptu.c T2 split mode + dev/camera.c frame start): GPTU0 programmed as the firmware
 * does it (boot A04D77BC, flash photo A04D7B00); the CIF frame start must start T2A/T2B and raise SRC7 (IRQ 92,
 * the firmware then takes the still), T2B underflow after 320 ms raises SRC6 (IRQ 93, flash done).  Before the
 * fix nothing came and every flash photo ended in "Cannot take the picture". */

#define GP0 PMB8876_GPTU0_BASE
static uint32_t R(uint32_t a) { uint32_t v = 0xDEADBEEF; CHECK(bus_read(a, 4, &v)); return v; }
static void run_timers_for(unsigned ms)
{
    uint64_t end = host_now_ns() + ms * 1000000ull;
    while (host_now_ns() < end) { struct timespec ts = { 0, 2000000 }; nanosleep(&ts, NULL); timers_run_due(); }
}

TEST(flashled_gptu_flash_sync)
{
    /* boot */
    W(GP0 + GPTU_CLC, 0x134);
    W(GP0 + GPTU_T012RUN, 0x4400);
    W(GP0 + GPTU_T2CON, 0x01048104);           /* split, T2A/T2B count down, one-shot */
    W(GP0 + GPTU_T2AIS, 0x60);
    W(GP0 + GPTU_OSEL, 0x05000004);
    W(GP0 + GPTU_SRSEL, 0x70);                 /* SRC7 = START_A, SRC6 = OUV_T2B */
    W(GP0 + GPTU_CLC, 0x135);                  /* disabled */
    /* no flash armed: camera frames do nothing */
    uint64_t s0 = gptu0_split_starts(0);
    gptu0_camera_vsync();
    CHECK_EQ(gptu0_split_starts(0), s0);
    /* flash photo: A04D7B00 */
    W(GP0 + GPTU_CLC, 0x136);
    W(GP0 + GPTU_OUT, 0x4100);
    W(GP0 + GPTU_T012RUN, 0x4400);
    W(GP0 + GPTU_T2, 0x190);
    W(GP0 + GPTU_T2, 0xFA000190);
    CHECK_EQ(R(GP0 + GPTU_T2), 0xFA000190);
    W(GP0 + GPTU_SRC7, 0x5000);
    W(GP0 + GPTU_SRC6, 0x5000);
    W(GP0 + GPTU_T2ES, 0x00040004);
    W(GP0 + GPTU_CLC, 0x8234);                 /* RMC 0x82: 200 kHz */
    CHECK_EQ(irq_level(PMB8876_GPTU0_SRC7_IRQ), 0);
    gptu0_camera_vsync();                      /* CIF frame start */
    CHECK_EQ(gptu0_split_starts(0), s0 + 1);
    CHECK_EQ(irq_level(PMB8876_GPTU0_SRC7_IRQ), 1);
    CHECK_EQ(irq_level(PMB8876_GPTU0_SRC6_IRQ), 0);
    CHECK(R(GP0 + GPTU_T012RUN) & GPTU_T012RUN_T2BRUN);
    W(GP0 + GPTU_SRC7, 0x4000);                /* ISR A04D769C clears it */
    CHECK_EQ(irq_level(PMB8876_GPTU0_SRC7_IRQ), 0);
    gptu0_camera_vsync();                      /* next frames: already running, no new start */
    CHECK_EQ(gptu0_split_starts(0), s0 + 1);
    run_timers_for(100);                       /* T2A (2 ms) over, T2B (320 ms) still running */
    CHECK_EQ(R(GP0 + GPTU_T012RUN) & GPTU_T012RUN_T2ARUN, 0);
    CHECK_EQ(irq_level(PMB8876_GPTU0_SRC6_IRQ), 0);
    run_timers_for(300);
    CHECK_EQ(irq_level(PMB8876_GPTU0_SRC6_IRQ), 1);
    CHECK_EQ(R(GP0 + GPTU_T012RUN) & GPTU_T012RUN_T2BRUN, 0);
    W(GP0 + GPTU_SRC6, 0x4000);
    W(GP0 + GPTU_CLC, 0x125);                  /* flash off (A04D72F0) */
    W(GP0 + GPTU_SRC7, 0);
    W(GP0 + GPTU_SRC6, 0);
    W(GP0 + GPTU_T2ES, 0);
    W(GP0 + GPTU_T2CON, 0);
}
