/* evdev.h — M2-T5 Linux evdev keyboard backend (phone: Nokia 2780 Flip keys -> EL71 keypad, flip -> slider).
 *
 *  --evdev           scan /dev/input/event* by device name (EVIOCGNAME):
 *                      "matrix_keypad" (event1, main keys), "qpnp_pon" (event0, red END/POWER + VOL-),
 *                      "soc:gpio_keys" (event3, VOL+ and the side key)  -> EVIOCGRAB (KaiOS gets nothing while the
 *                                                                          runner runs; released by the kernel on exit);
 *                      "hall_sensor" (event2, key 249 down = flip closed) -> read WITHOUT grab, drives the EL71
 *                                                                          slider switch (GPIO OPEN_CLOSE_SW2);
 *                      "el71n-inject" (tools/phone/evinj.c uinput test device) -> no grab, keys + 249 = flip.
 *                    Mapping table: evdev.c map[] (documented in STATUS.md / README-phone.md).
 *  --evdev-nograb    do not grab (tests: events written with sendevent into the real nodes reach the runner;
 *                    a grabbed node drops events injected by other processes)
 *  --evdev-dir DIR   scan DIR instead of /dev/input
 * Emergency exit (only with --evdev-emergency; default exit = EL71's own switch-off -> PMIC PowerOff -> exit 0): red END/POWER held >= 3 s, or '*' and '#' held together >= 1 s
 * -> "evdev EMERGENCY EXIT" in the log, ipc_request_exit(EVDEV_EXIT_CODE); if thread F does not exit within
 * 4 s the evdev thread calls _exit() itself.  The wrapper (tools/phone/runh.sh) then restarts KaiOS.
 * Thread "evdev" (ipc_spawn) polls the device fds; keys go through input.h key_event() (queued, delivered by the
 * keypad model on thread F; evdev_init calls keypad_poll_start()). */
#pragma once
#include "el71.h"

#define EVDEV_EXIT_CODE   9
#define EVDEV_END_HOLD_MS 3000
#define EVDEV_SH_HOLD_MS  1000

extern int evdev_opt;             /* --evdev */
extern int evdev_opt_nograb;      /* --evdev-nograb */
extern int evdev_opt_emergency;   /* --evdev-emergency (tests/debug only) */
extern const char *evdev_opt_dir; /* --evdev-dir (default /dev/input) */

void evdev_init(void);            /* main.c after ipc_init(); no-op without --evdev */

/* --- exposed for tests (tests/test_evdev.c) --- */
enum { EVR_KEYS = 1, EVR_FLIP = 2 };            /* role bits of a device */
int  evdev_map_key(unsigned linux_code);        /* Linux KEY_* -> EL71 key (input.h), -1 = not mapped */
int  evdev_set_menu_key(const char *mode);     /* Menu key mode (EL71_MENU_KEY): overlay|music|lsoft; NULL = overlay; -1 bad */
int  evdev_role_for_name(const char *name, int *grab);   /* 0 = not ours */
/* feed one EV_KEY event of a device with ROLE at time now_ns; returns 1 if the emergency exit fired */
int  evdev_feed(int role, unsigned code, int value, uint64_t now_ns);
/* check hold timers at now_ns; returns 1 if the emergency exit fired; *next_ms = poll timeout (-1 = none) */
int  evdev_tick(uint64_t now_ns, int *next_ms);
void evdev_reset_state(void);                   /* tests: forget held keys */
extern void (*evdev_exit_fn)(int code);         /* default ipc_request_exit (tests replace it) */
