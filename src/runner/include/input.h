/* input.h — key input into the EL71 keypad model.
 * Frontends (IPC, evdev, scenario scripts) call key_event(code, down).  The keypad model (T9) registers itself
 * as the sink and turns it into PORT0..2 bits + IRQ 108/111.  Calls may come from thread H: the sink must only
 * queue (or the input module queues for it) — key_event() queues and input_poll() (thread F) delivers.
 *
 * code = EL71 key: matrix position KEYM(a, b) = siemens-sg2-elka.toml [a, b] or a "whole row" key KEY_ROW(a)
 * (END_CALL/CAMERA/PTT/VOL_UP/VOL_DOWN = [a, 0..8]).  NOTE (M1-T9, verified on the image): pmb887x-emu reads
 * the toml pair as [KP_IN, KP_OUT...], so a = input bit, b = output; the out/in names below are historical. */
#pragma once
#include "el71.h"

#define KEYM(out, in)  (((out) << 4) | (in))
#define KEY_ROW(out)   (0x100 | (out))
#define KEY_OUT(c)     (((c) >> 4) & 0xF)
#define KEY_IN(c)      ((c) & 0xF)
#define KEY_IS_ROW(c)  ((c) & 0x100)

enum el71_key {
    EKEY_NAV_UP = KEYM(0, 3), EKEY_NAV_RIGHT = KEYM(1, 3), EKEY_NAV_CENTER = KEYM(2, 3),
    EKEY_NAV_LEFT = KEYM(3, 3), EKEY_NAV_DOWN = KEYM(4, 3),
    EKEY_SEND = KEYM(0, 6), EKEY_MUSIC = KEYM(1, 6), EKEY_PLAY_PAUSE = KEYM(2, 6),
    EKEY_SOFT_LEFT = KEYM(3, 6), EKEY_SOFT_RIGHT = KEYM(4, 6),
    EKEY_1 = KEYM(1, 0), EKEY_2 = KEYM(1, 1), EKEY_3 = KEYM(1, 2),
    EKEY_4 = KEYM(2, 0), EKEY_5 = KEYM(2, 1), EKEY_6 = KEYM(2, 2),
    EKEY_7 = KEYM(3, 0), EKEY_8 = KEYM(3, 1), EKEY_9 = KEYM(3, 2),
    EKEY_STAR = KEYM(4, 0), EKEY_0 = KEYM(4, 1), EKEY_HASH = KEYM(4, 2),
    EKEY_END_CALL = KEY_ROW(0), EKEY_CAMERA = KEY_ROW(1), EKEY_PTT = KEY_ROW(2),
    EKEY_VOL_UP = KEY_ROW(3), EKEY_VOL_DOWN = KEY_ROW(4),
    /* not an EL71 key: the gamepad's Xbox button (overlay trigger, dev/rsvc_ovl.c).  Never reaches the keypad model:
     * input_poll() hands it to the Xbox hook (thread F).  Sources: dev/btpad.c (always, even with the pad's EL71 keys
     * off), pad.map "BUTTON=XBOX", evdev KEY_HOMEPAGE (test hook: evinj "xbox"), scenario "key XBOX". */
    EKEY_XBOX = 0x200,
    /* not an EL71 key either: the Nokia's Menu key (evdev KEY_MENU, scenario "key MENU").  input_poll() decides at
     * the press: an overlay daemon polled within 5 s (the alive hook) -> the Xbox hook, exactly like EKEY_XBOX (opens
     * and closes the overlay); else the EL71 left soft key (the release follows the press).  EL71_MENU_KEY=music in
     * evdev.c sends EKEY_MUSIC instead (the old mapping: the firmware's media app on top of anything). */
    EKEY_MENU_OVL = 0x201,
    EKEY_MENU_FALLBACK = EKEY_SOFT_LEFT,
};

void key_event(int code, int down);          /* any thread */
int  input_poll(void);                       /* thread F: deliver queued events to the sink; returns count */
int  input_poll_keys(void (*fn)(int code, int down));   /* crash screen: keys to fn, switches to their sink */

typedef void (*key_sink_fn)(int code, int down);
void input_set_sink(key_sink_fn fn);         /* keypad model */
/* runner-side key handling before the keypad model (thread F): return nonzero = the event is taken, the firmware
 * does not see it (dev/dsp_audio.c: the Nokia volume keys while a Java application is in front) */
typedef int (*key_filter_fn)(int code, int down);
void input_set_key_filter(key_filter_fn fn);
key_filter_fn input_get_key_filter(void);    /* tests: save / restore */

/* Separate non-key switches (flip/slider -> GPIO OPEN_CLOSE_SW2 + EXTI), routed the same way. */
enum { SW_SLIDER = 1 };
void switch_event(int sw, int state);
typedef void (*switch_sink_fn)(int sw, int state);
void input_set_switch_sink(switch_sink_fn fn);

int key_from_name(const char *name);

typedef void (*xbox_hook_fn)(int down);
void input_set_xbox_hook(xbox_hook_fn fn);   /* dev/rsvc_ovl.c */
xbox_hook_fn input_get_xbox_hook(void);      /* tests: save / restore */
/* nonzero = an overlay daemon is polling (EKEY_MENU_OVL goes to the Xbox hook); dev/rsvc_ovl.c */
typedef int (*ovl_alive_fn)(void);
void input_set_ovl_alive(ovl_alive_fn fn);
ovl_alive_fn input_get_ovl_alive(void);      /* tests */         /* "NAV_UP", "1", "SOFT_LEFT"... -> code, -1 if unknown */
