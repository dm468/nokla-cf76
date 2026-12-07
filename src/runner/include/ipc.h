/* ipc.h — headless frontends (M1-T9).
 *  --png DIR      DIR/last.png at most once per second on display_frame_done() and at exit
 *                 (DIR/frame-NNNNN.png for every frame with --png-all).
 *  --ipc [HOST:]PORT  TCP server speaking elfloader3-linux common/IpcProto.h (so its host-helper GUI and
 *                 run_elf.py-style clients work): on connect SCREEN(240,320) + full REDRAW; REDRAW after frames
 *                 (whole screen ARGB32 = bytes B,G,R,A; rect x,y,x2,y2 inclusive = dirty hint), <= 30/s;
 *                 KEY_EVENT (PRESS/RELEASE; REPEAT ignored) -> input.h key_event().  One client at a time,
 *                 a new connection replaces the old one; keys held by a client are released on disconnect.
 *                 PORT 0 = ephemeral (ipc_port() tells which).  Runs on its own thread "ipc".
 *  --scn FILE     built-in scenario player (src/scn.c, thread "scn"), run.py / run_elf.py syntax:
 *                   wait S | key NAME [HOLD_S] | long NAME | down NAME | up NAME | shot NAME | flip open|close
 *                   | waitframe [TIMEOUT_S] | log TEXT | quit [CODE]          ('#' comments)
 *                 Times follow host_now_ns() (virtual with --vtime).  shot -> DIR/NN-NAME.png (DIR = --png or
 *                 "scn-out").  End of file = quit 0 (the runner exits with that code).
 * Frame snapshot: the display listener (thread F) copies dirty rows into a locked snapshot; other threads read
 * it with ipc_snapshot() (falls back to the live shadow frame before the first frame_done). */
#pragma once
#include "el71.h"

void ipc_init(const char *png_dir, const char *ipc_addr);
void ipc_png_dump(const char *name);   /* write DIR/name (if --png) */
extern int ipc_png_all;
extern const char *ipc_scn_path;       /* --scn FILE (main.c) */

int  ipc_port(void);                   /* bound TCP port of --ipc, 0 if none */
int  ipc_clients(void);                /* connections accepted so far */
/* copy the latest complete frame (LCD_W*LCD_H RGB565, stride LCD_W) into dst; returns frame_done count */
uint32_t ipc_snapshot(uint16_t *dst);
/* wait (real time) until frame count > after or timeout_ms; returns the count */
uint32_t ipc_wait_frame(uint32_t after, int timeout_ms);
/* request a clean exit of the runner from any thread (signal to thread F -> runner_exit(code)) */
void ipc_request_exit(int code);

/* start a detached helper thread with all asynchronous signals blocked (they belong to thread F) */
int ipc_spawn(const char *name, void *(*fn)(void *), void *arg);

/* IpcProto keycode (enum IpcKeyCode index) + modifiers -> EL71 key code (input.h), -1 if not mapped */
int ipc_key_to_el71(uint32_t ipc_key, uint32_t modifiers);

/* keypad model (dev/keypad.c): drain the input.h queue on thread F every 10 ms (frontends call this once) */
void keypad_poll_start(void);

/* scenario player (scn.c) */
void scn_start(const char *path, const char *shot_dir);
int  scn_key_from_name(const char *name);   /* input.h names + run.py qemu names (f1, ret...) + run_elf names */
