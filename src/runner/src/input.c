/* input.c — key/switch event queue (any thread -> thread F) and sink registration (input.h). */
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include "input.h"
#include "log.h"

#define QLEN 256
static struct { int kind, code, val; } q[QLEN];
static volatile unsigned q_head, q_tail;   /* single consumer (F); producers serialised by a spin flag */
static volatile int q_lock;
static key_sink_fn key_sink;
static switch_sink_fn sw_sink;
static key_filter_fn key_filter;
static xbox_hook_fn xbox_hook;
static ovl_alive_fn ovl_alive;
static int menu_route = -1;                  /* EKEY_MENU_OVL: route of the press (0 key, 1 overlay), -1 none */

void input_set_sink(key_sink_fn fn) { key_sink = fn; }
void input_set_key_filter(key_filter_fn fn) { key_filter = fn; }
key_filter_fn input_get_key_filter(void) { return key_filter; }
void input_set_switch_sink(switch_sink_fn fn) { sw_sink = fn; }
void input_set_xbox_hook(xbox_hook_fn fn) { xbox_hook = fn; }
xbox_hook_fn input_get_xbox_hook(void) { return xbox_hook; }
void input_set_ovl_alive(ovl_alive_fn fn) { ovl_alive = fn; }
ovl_alive_fn input_get_ovl_alive(void) { return ovl_alive; }

void input_wake(void);
static void push(int kind, int code, int val)
{
    while (__atomic_exchange_n(&q_lock, 1, __ATOMIC_ACQUIRE)) ;
    unsigned h = q_head;
    if (h - q_tail < QLEN) {
        q[h % QLEN].kind = kind; q[h % QLEN].code = code; q[h % QLEN].val = val;
        __atomic_store_n(&q_head, h + 1, __ATOMIC_RELEASE);
    } else LOGW("input", "queue full, event dropped");
    __atomic_store_n(&q_lock, 0, __ATOMIC_RELEASE);
    input_wake();
}

/* power: a queued event wakes the consumer at once (dev/keypad.c posts its poll timer to thread F), so F does not
 * have to drain the queue every 10 ms; weak no-op without a keypad model */
__attribute__((weak)) void input_wake(void) {}

void key_event(int code, int down) { push(0, code, down); }
void switch_event(int sw, int state) { push(1, sw, state); }

int input_poll(void)
{
    int n = 0;
    while (q_tail != __atomic_load_n(&q_head, __ATOMIC_ACQUIRE)) {
        unsigned t = q_tail;
        int kind = q[t % QLEN].kind, code = q[t % QLEN].code, val = q[t % QLEN].val;
        __atomic_store_n(&q_tail, t + 1, __ATOMIC_RELEASE);
        if (kind == 0) {
            if (code == EKEY_XBOX) { if (xbox_hook) xbox_hook(val); n++; continue; }   /* never the keypad model */
            if (code == EKEY_MENU_OVL) {     /* Nokia Menu: overlay trigger, or the left soft key without a daemon */
                if (val) {
                    if (menu_route >= 0) { n++; continue; }                  /* second press without a release */
                    menu_route = xbox_hook && ovl_alive && ovl_alive();
                    LOGD("input", "Menu -> %s", menu_route ? "overlay" : "left soft key (no overlay daemon)");
                } else if (menu_route < 0) { n++; continue; }                /* release of a press not seen */
                int route = menu_route;
                if (!val) menu_route = -1;
                if (route) { xbox_hook(val); n++; continue; }
                code = EKEY_MENU_FALLBACK;
            }
            if (key_filter && key_filter(code, val)) { n++; continue; }   /* taken by the runner (thread F) */
            if (key_sink) key_sink(code, val);
            else LOGW("input", "key %03x %s dropped: no keypad model", code, val ? "down" : "up");
        } else {
            if (sw_sink) sw_sink(code, val);
            else LOGW("input", "switch %d=%d dropped: no sink", code, val);
        }
        n++;
    }
    return n;
}

/* crash screen (crash.c, thread F): key events go to fn (no filter, no keypad model, Xbox/Menu as their own codes),
 * switches (flip) to the switch sink as usual, so the slider pin and the panel follow the flip */
int input_poll_keys(void (*fn)(int code, int down))
{
    int n = 0;
    while (q_tail != __atomic_load_n(&q_head, __ATOMIC_ACQUIRE)) {
        unsigned t = q_tail;
        int kind = q[t % QLEN].kind, code = q[t % QLEN].code, val = q[t % QLEN].val;
        __atomic_store_n(&q_tail, t + 1, __ATOMIC_RELEASE);
        if (kind == 0) { if (fn) fn(code, val); }
        else if (sw_sink) sw_sink(code, val);
        n++;
    }
    return n;
}

static const struct { const char *name; int code; } names[] = {
    { "NAV_UP", EKEY_NAV_UP }, { "UP", EKEY_NAV_UP }, { "NAV_DOWN", EKEY_NAV_DOWN }, { "DOWN", EKEY_NAV_DOWN },
    { "NAV_LEFT", EKEY_NAV_LEFT }, { "LEFT", EKEY_NAV_LEFT }, { "NAV_RIGHT", EKEY_NAV_RIGHT }, { "RIGHT", EKEY_NAV_RIGHT },
    { "NAV_CENTER", EKEY_NAV_CENTER }, { "CENTER", EKEY_NAV_CENTER }, { "OK", EKEY_NAV_CENTER },
    { "SEND", EKEY_SEND }, { "MUSIC", EKEY_MUSIC }, { "PLAY_PAUSE", EKEY_PLAY_PAUSE },
    { "SOFT_LEFT", EKEY_SOFT_LEFT }, { "LSOFT", EKEY_SOFT_LEFT }, { "SOFT_RIGHT", EKEY_SOFT_RIGHT }, { "RSOFT", EKEY_SOFT_RIGHT },
    { "1", EKEY_1 }, { "2", EKEY_2 }, { "3", EKEY_3 }, { "4", EKEY_4 }, { "5", EKEY_5 }, { "6", EKEY_6 },
    { "7", EKEY_7 }, { "8", EKEY_8 }, { "9", EKEY_9 }, { "0", EKEY_0 }, { "*", EKEY_STAR }, { "STAR", EKEY_STAR },
    { "#", EKEY_HASH }, { "HASH", EKEY_HASH },
    { "END_CALL", EKEY_END_CALL }, { "END", EKEY_END_CALL }, { "POWER", EKEY_END_CALL }, { "CAMERA", EKEY_CAMERA },
    { "PTT", EKEY_PTT }, { "VOL_UP", EKEY_VOL_UP }, { "VOL_DOWN", EKEY_VOL_DOWN }, { "XBOX", EKEY_XBOX },
    { "MENU", EKEY_MENU_OVL },
};

int key_from_name(const char *name)
{
    for (size_t i = 0; i < ARRAY_SIZE(names); i++)
        if (!strcasecmp(names[i].name, name)) return names[i].code;
    return -1;
}
