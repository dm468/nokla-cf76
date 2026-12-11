/* scn.c — built-in scenario player (--scn FILE, ipc.h; M1-T9).  Syntax of fwsrc/emu/run.py and
 * duke3d/tests/emu/run_elf.py, one step per line, '#' comments:
 *   wait S              sleep S seconds of runner time (host_now_ns: virtual with --vtime)
 *   key NAME [HOLD]     press, hold HOLD s (default 0.2), release, then 0.3 s settle
 *   long NAME           press 1.5 s
 *   down NAME / up NAME raw press / release
 *   shot NAME           DIR/NN-NAME.png of the latest frame (NN = shot counter, like run.py)
 *   flip open|close     slider/flip switch (input.h switch_event SW_SLIDER, 1 = open)
 *   waitframe [S]       wait for the next display_frame_done (default 10 s, real time)
 *   waitmt [S]          EL71_GSM=hle: wait until an incoming call is presented to EL71 (default 60 s)
 *   log TEXT            write TEXT to the runner log
 *   peek ADDR [N]       log N (default 16, <= 64) bytes of guest memory at hex ADDR (debugging)
 *   quit [CODE]         stop the runner (end of file = quit 0)
 * Key names: input.h names (NAV_UP, SOFT_LEFT, 1, *, END_CALL...), run.py qemu names (f1 f2 f3 f4 f5 f6 f7 f8,
 * ret, kp_enter, up, down, left, right, kp_add, kp_subtract, kp_multiply, kp_divide, 0-9) and run_elf.py names
 * (enter, lsoft, rsoft, green, red, star, hash, volup, voldown, camera). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <time.h>
#include <errno.h>
#include "ipc.h"
#include "input.h"
#include "display.h"
#include "timers.h"
#include "log.h"
#include "mem.h"

static const struct { const char *name; int code; } alias[] = {
    /* run.py (qemu sendkey names, pmb887x-emu board/keyboard.c) */
    { "f1", EKEY_SOFT_LEFT }, { "f2", EKEY_SOFT_RIGHT }, { "f3", EKEY_SEND }, { "f4", EKEY_END_CALL },
    { "f5", EKEY_MUSIC }, { "f6", EKEY_PLAY_PAUSE }, { "f7", EKEY_PTT }, { "f8", EKEY_CAMERA },
    { "ret", EKEY_NAV_CENTER }, { "kp_enter", EKEY_NAV_CENTER }, { "kp_add", EKEY_VOL_UP },
    { "kp_subtract", EKEY_VOL_DOWN }, { "kp_multiply", EKEY_STAR }, { "kp_divide", EKEY_HASH },
    /* run_elf.py */
    { "enter", EKEY_NAV_CENTER }, { "lsoft", EKEY_SOFT_LEFT }, { "rsoft", EKEY_SOFT_RIGHT },
    { "green", EKEY_SEND }, { "red", EKEY_END_CALL }, { "volup", EKEY_VOL_UP }, { "voldown", EKEY_VOL_DOWN },
};

int scn_key_from_name(const char *name)
{
    for (size_t i = 0; i < ARRAY_SIZE(alias); i++)
        if (!strcasecmp(alias[i].name, name)) return alias[i].code;
    return key_from_name(name);
}

static char *scn_path, *shot_dir;
static int nshots;

static void sleep_real_ms(int ms)
{
    struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };
    while (nanosleep(&ts, &ts) && errno == EINTR) ;
}

/* wait s seconds of runner time (follows --vtime) */
static void wait_s(double s)
{
    uint64_t end = host_now_ns() + (uint64_t)(s * 1e9);
    for (;;) {
        uint64_t now = host_now_ns();
        if (now >= end) return;
        uint64_t left_ms = (end - now) / 1000000;
        sleep_real_ms(left_ms > 50 ? 50 : (int)left_ms + 1);
    }
}

static void shot(const char *name)
{
    static uint16_t fb[LCD_W * LCD_H];
    uint32_t frames = ipc_snapshot(fb);
    char path[512];
    snprintf(path, sizeof path, "%s/%02d-%s.png", shot_dir, ++nshots, name);
    if (png_write_rgb565(path, fb, LCD_W, LCD_H, LCD_W)) LOGE("scn", "shot %s: write failed", path);
    else LOGI("scn", "shot %s (%u frames so far%s)", path, frames, frames ? "" : ", live shadow frame");
}

static int key_or_warn(const char *name, int line)
{
    int c = name ? scn_key_from_name(name) : -1;
    if (c < 0) LOGW("scn", "line %d: unknown key '%s'", line, name ? name : "");
    return c;
}

static void *scn_thread(void *arg)
{
    (void)arg;
    FILE *f = fopen(scn_path, "r");
    if (!f) { LOGE("scn", "cannot open %s: %s", scn_path, strerror(errno)); ipc_request_exit(2); return NULL; }
    LOGI("scn", "scenario %s, shots -> %s/", scn_path, shot_dir);
    char buf[512];
    int line = 0, code = 0;
    uint64_t t0 = host_now_ns();
    while (fgets(buf, sizeof buf, f)) {
        line++;
        char *hash = strchr(buf, '#');          /* comments as in run.py: the # key is "hash" */
        if (hash) *hash = 0;
        char *w[4] = { 0 };
        int n = 0;
        for (char *t = strtok(buf, " \t\r\n"); t && n < 4; t = strtok(NULL, " \t\r\n")) w[n++] = t;
        if (!n) continue;
        double at = (host_now_ns() - t0) / 1e9;
        if (!strcmp(w[0], "log")) {
            LOGI("scn", "[%.1fs] %s%s%s%s%s", at, w[1] ? w[1] : "", w[2] ? " " : "", w[2] ? w[2] : "", w[3] ? " " : "", w[3] ? w[3] : "");
            continue;
        }
        LOGI("scn", "[%.1fs] line %d: %s%s%s%s%s", at, line, w[0], w[1] ? " " : "", w[1] ? w[1] : "", w[2] ? " " : "", w[2] ? w[2] : "");
        if (!strcmp(w[0], "wait")) wait_s(w[1] ? atof(w[1]) : 1);
        else if (!strcmp(w[0], "waitmt")) {      /* EL71_GSM=hle: until an incoming call is presented (or S s) */
            extern unsigned gsmrr_mt_setups(void) __attribute__((weak));
            static unsigned seen;
            uint64_t end = host_now_ns() + (uint64_t)((w[1] ? atof(w[1]) : 60) * 1e9);
            while (host_now_ns() < end && !(gsmrr_mt_setups && gsmrr_mt_setups() > seen)) wait_s(0.2);
            if (gsmrr_mt_setups) seen = gsmrr_mt_setups();
            if (host_now_ns() >= end) { LOGW("scn", "waitmt: timeout, no incoming call: scenario ends here"); code = 4; break; }
            LOGI("scn", "waitmt: incoming call presented");
        }
        else if (!strcmp(w[0], "key") || !strcmp(w[0], "long")) {
            int c = key_or_warn(w[1], line);
            if (c < 0) continue;
            double hold = !strcmp(w[0], "long") ? 1.5 : w[2] ? atof(w[2]) : 0.2;
            key_event(c, 1);
            wait_s(hold);
            key_event(c, 0);
            wait_s(0.3);
        } else if (!strcmp(w[0], "down") || !strcmp(w[0], "up")) {
            int c = key_or_warn(w[1], line);
            if (c >= 0) key_event(c, w[0][0] == 'd');
        } else if (!strcmp(w[0], "shot")) shot(w[1] ? w[1] : "shot");
        else if (!strcmp(w[0], "flip")) switch_event(SW_SLIDER, w[1] && !strcmp(w[1], "open"));
        else if (!strcmp(w[0], "peek") && w[1]) {
            uint32_t a = strtoul(w[1], NULL, 16), len = w[2] ? strtoul(w[2], NULL, 0) : 16;
            if (len > 64) len = 64;
            if (!mem_readable(a, len)) { LOGW("scn", "peek %08x: not mapped", a); continue; }
            char hex[64 * 3 + 1]; hex[0] = 0;
            for (uint32_t i = 0; i < len; i++)
                sprintf(hex + i * 3, " %02x", ((volatile uint8_t *)(uintptr_t)a)[i]);
            LOGI("scn", "peek %08x:%s", a, hex);
        } else if (!strcmp(w[0], "waitframe")) {
            uint32_t now = ipc_wait_frame(0, 0);
            uint32_t got = ipc_wait_frame(now, (int)((w[1] ? atof(w[1]) : 10) * 1000));
            if (got == now) LOGW("scn", "line %d: no new frame (still %u)", line, got);
        } else if (!strcmp(w[0], "quit")) { code = w[1] ? atoi(w[1]) : 0; break; }
        else LOGW("scn", "line %d: unknown command '%s'", line, w[0]);
    }
    fclose(f);
    LOGI("scn", "scenario done after %.1f s (%d shots), exit %d", (host_now_ns() - t0) / 1e9, nshots, code);
    ipc_request_exit(code);
    return NULL;
}

void scn_start(const char *path, const char *dir)
{
    scn_path = strdup(path);
    shot_dir = strdup(dir);
    if (ipc_spawn("scn", scn_thread, NULL)) die("scn: cannot start thread");
}
