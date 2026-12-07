/* display.h — host view of the EL71 panel (240x320 RGB565).
 * The LCD model (T8) owns the pixels: it writes into display_get()->pix (shadow GRAM, row-major, stride in
 * pixels) and reports changes with display_mark_dirty(); at the end of a transfer/frame it calls
 * display_frame_done(), which notifies listeners (PNG dumper, IPC, fb0 backend) with the accumulated dirty rect. */
#pragma once
#include "el71.h"

#define LCD_W 240
#define LCD_H 320

typedef struct rect { int x0, y0, x1, y1; } rect_t;   /* [x0,x1) x [y0,y1); empty if x0 >= x1 */

typedef struct display {
    uint16_t *pix;        /* LCD_W*LCD_H RGB565 */
    int w, h, stride;     /* stride in pixels */
    rect_t dirty;         /* accumulated since last frame_done */
    uint32_t frames;      /* frame_done count */
} display_t;

display_t *display_get(void);
void display_mark_dirty(int x0, int y0, int x1, int y1);
void display_frame_done(void);

typedef void (*display_listener_fn)(const display_t *d, rect_t dirty);
void display_add_listener(display_listener_fn fn);

/* PNG (RGB8, zlib stored blocks, no external libs) */
int display_write_png(const char *path);
int png_write_rgb565(const char *path, const uint16_t *pix, int w, int h, int stride);
