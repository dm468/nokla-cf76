/* tests/test_evdev.c — M2-T5 evdev backend logic: Nokia -> EL71 key map, device roles, key delivery through the
 * keypad model, flip -> slider GPIO, emergency exit combos.  `make test TESTS=evdev` */
#include <string.h>
#include <linux/input.h>
#include "test.h"
#include "input.h"
#include "evdev.h"
#include "sysregs.h"

uint32_t keypad_port(int n);
void keypad_attach(void);
void keypad_poll_stop(void);

static int exit_calls, exit_code;
static void fake_exit(int code) { exit_calls++; exit_code = code; }
static void (*saved_exit)(int);

#define MS 1000000ull

TEST(evdev_map)
{
    CHECK_EQ(evdev_map_key(KEY_1), EKEY_1);
    CHECK_EQ(evdev_map_key(KEY_0), EKEY_0);
    CHECK_EQ(evdev_map_key(522), EKEY_STAR);
    CHECK_EQ(evdev_map_key(523), EKEY_HASH);
    CHECK_EQ(evdev_map_key(KEY_OK), EKEY_NAV_CENTER);
    CHECK_EQ(evdev_map_key(KEY_UP), EKEY_NAV_UP);
    CHECK_EQ(evdev_map_key(KEY_LEFT), EKEY_NAV_LEFT);
    CHECK_EQ(evdev_map_key(KEY_OPTION), EKEY_SOFT_LEFT);
    CHECK_EQ(evdev_map_key(KEY_INFO), EKEY_SOFT_RIGHT);
    CHECK_EQ(evdev_map_key(KEY_SEND), EKEY_SEND);
    CHECK_EQ(evdev_map_key(KEY_POWER), EKEY_END_CALL);
    CHECK_EQ(evdev_map_key(KEY_VOLUMEUP), EKEY_VOL_UP);
    CHECK_EQ(evdev_map_key(249), -1);
    CHECK_EQ(evdev_map_key(KEY_A), -1);
    /* Menu: the overlay trigger by default (EL71_MENU_KEY), music = the old EL71 MUSIC key, lsoft */
    CHECK_EQ(evdev_set_menu_key(NULL), 0);
    CHECK_EQ(evdev_map_key(KEY_MENU), EKEY_MENU_OVL);
    CHECK_EQ(evdev_set_menu_key("music"), 0);
    CHECK_EQ(evdev_map_key(KEY_MENU), EKEY_MUSIC);
    CHECK_EQ(evdev_set_menu_key("lsoft"), 0);
    CHECK_EQ(evdev_map_key(KEY_MENU), EKEY_SOFT_LEFT);
    CHECK_EQ(evdev_set_menu_key("bogus"), -1);
    CHECK_EQ(evdev_map_key(KEY_MENU), EKEY_MENU_OVL);
    CHECK_EQ(evdev_map_key(KEY_BACK), EKEY_PLAY_PAUSE);
    int g = -1;
    CHECK_EQ(evdev_role_for_name("matrix_keypad", &g), EVR_KEYS); CHECK_EQ(g, 1);
    CHECK_EQ(evdev_role_for_name("qpnp_pon", &g), EVR_KEYS); CHECK_EQ(g, 1);
    CHECK_EQ(evdev_role_for_name("soc:gpio_keys", &g), EVR_KEYS); CHECK_EQ(g, 1);
    CHECK_EQ(evdev_role_for_name("hall_sensor", &g), EVR_FLIP); CHECK_EQ(g, 0);
    CHECK_EQ(evdev_role_for_name("el71n-inject", &g), EVR_KEYS | EVR_FLIP); CHECK_EQ(g, 0);
    CHECK_EQ(evdev_role_for_name("msm8952-snd-card-mtp Headset Jack", &g), 0);
}

TEST(evdev_keys_and_flip)
{
    keypad_attach();
    evdev_reset_state();
    if (evdev_exit_fn != fake_exit) saved_exit = evdev_exit_fn;
    evdev_exit_fn = fake_exit;
    exit_calls = 0;
    /* OK down/up -> NAV_CENTER [2,3] = PORT0 byte 3 bit 2 */
    CHECK_EQ(evdev_feed(EVR_KEYS, KEY_OK, 1, 1000 * MS), 0);
    input_poll();
    CHECK_EQ(keypad_port(0), 0xFFFFFFFF & ~(1u << (24 + 2)));
    CHECK_EQ(evdev_feed(EVR_KEYS, KEY_OK, 2, 1100 * MS), 0);      /* autorepeat ignored */
    CHECK_EQ(evdev_feed(EVR_KEYS, KEY_OK, 0, 1200 * MS), 0);
    input_poll();
    CHECK_EQ(keypad_port(0), 0xFFFFFFFF);
    /* hall device: only 249 counts; keys from a flip-only device are ignored */
    CHECK_EQ(evdev_feed(EVR_FLIP, KEY_OK, 1, 1300 * MS), 0);
    input_poll();
    CHECK_EQ(keypad_port(0), 0xFFFFFFFF);
    CHECK_EQ(gpio_slider_closed(), 0);
    evdev_feed(EVR_FLIP, 249, 1, 1400 * MS);                       /* flip closed -> slider closed */
    input_poll();
    CHECK_EQ(gpio_slider_closed(), 1);
    evdev_feed(EVR_FLIP, 249, 0, 1500 * MS);
    input_poll();
    CHECK_EQ(gpio_slider_closed(), 0);
    /* 249 from a keys-only device is not a flip */
    evdev_feed(EVR_KEYS, 249, 1, 1600 * MS);
    input_poll();
    CHECK_EQ(gpio_slider_closed(), 0);
    evdev_feed(EVR_KEYS, 249, 0, 1700 * MS);
    CHECK_EQ(exit_calls, 0);
    evdev_exit_fn = saved_exit;
}

TEST(evdev_emergency)
{
    keypad_attach();
    /* default (no --evdev-emergency): END held long is just the EL71 END key, no runner exit */
    evdev_opt_emergency = 0;
    if (evdev_exit_fn != fake_exit) saved_exit = evdev_exit_fn;
    evdev_exit_fn = fake_exit;
    evdev_reset_state(); exit_calls = 0;
    evdev_feed(EVR_KEYS, KEY_POWER, 1, 1000 * MS);
    CHECK_EQ(evdev_tick(9000 * MS, NULL), 0);
    evdev_feed(EVR_KEYS, 522, 1, 9000 * MS); evdev_feed(EVR_KEYS, 523, 1, 9000 * MS);
    CHECK_EQ(evdev_tick(12000 * MS, NULL), 0);
    CHECK_EQ(exit_calls, 0);
    evdev_feed(EVR_KEYS, KEY_POWER, 0, 12000 * MS); evdev_feed(EVR_KEYS, 522, 0, 12000 * MS); evdev_feed(EVR_KEYS, 523, 0, 12000 * MS);
    evdev_opt_emergency = 1;
    if (evdev_exit_fn != fake_exit) saved_exit = evdev_exit_fn;
    evdev_exit_fn = fake_exit;
    int next;
    /* END short press: no exit */
    evdev_reset_state(); exit_calls = 0;
    evdev_feed(EVR_KEYS, KEY_POWER, 1, 10000 * MS);
    CHECK_EQ(evdev_tick(11000 * MS, &next), 0);
    CHECK(next > 1900 && next <= 2001);
    evdev_feed(EVR_KEYS, KEY_POWER, 0, 11500 * MS);
    CHECK_EQ(evdev_tick(20000 * MS, &next), 0);
    CHECK_EQ(next, -1);
    CHECK_EQ(exit_calls, 0);
    /* END held 3 s -> exit once */
    evdev_feed(EVR_KEYS, KEY_POWER, 1, 30000 * MS);
    CHECK_EQ(evdev_tick(32999 * MS, &next), 0);
    CHECK_EQ(evdev_tick(33000 * MS, &next), 1);
    CHECK_EQ(evdev_tick(34000 * MS, &next), 0);
    CHECK_EQ(exit_calls, 1);
    CHECK_EQ(exit_code, EVDEV_EXIT_CODE);
    /* '*' then '#' held together 1 s */
    evdev_reset_state(); exit_calls = 0;
    evdev_feed(EVR_KEYS, 522, 1, 40000 * MS);
    CHECK_EQ(evdev_tick(42000 * MS, &next), 0);                    /* '*' alone: nothing */
    CHECK_EQ(next, -1);
    evdev_feed(EVR_KEYS, 523, 1, 42000 * MS);
    CHECK_EQ(evdev_tick(42500 * MS, &next), 0);
    evdev_feed(EVR_KEYS, 523, 0, 42600 * MS);                      /* released early: timer cancelled */
    CHECK_EQ(evdev_tick(44000 * MS, &next), 0);
    CHECK_EQ(exit_calls, 0);
    evdev_feed(EVR_KEYS, 523, 1, 45000 * MS);
    CHECK_EQ(evdev_feed(EVR_KEYS, KEY_1, 1, 45999 * MS), 0);
    CHECK_EQ(evdev_feed(EVR_KEYS, KEY_1, 0, 46000 * MS), 1);       /* fired by the event-time check too */
    CHECK_EQ(exit_calls, 1);
    evdev_reset_state();
    evdev_exit_fn = saved_exit;
    /* release what the test pressed in the keypad model */
    evdev_opt_emergency = 0;
    key_event(EKEY_STAR, 0); key_event(EKEY_HASH, 0); key_event(EKEY_END_CALL, 0);
    input_poll();
    for (int i = 0; i < 3; i++) CHECK_EQ(keypad_port(i), 0xFFFFFFFF);
}
