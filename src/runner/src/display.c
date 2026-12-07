/* display.c — shadow frame (240x320 RGB565), dirty rect, listeners, PNG writer without zlib (display.h). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "display.h"
#include "log.h"

static uint16_t frame[LCD_W * LCD_H];
static display_t disp = { frame, LCD_W, LCD_H, LCD_W, { 0, 0, 0, 0 }, 0 };
static display_listener_fn listeners[8];
static int nlisteners;

display_t *display_get(void) { return &disp; }

void display_mark_dirty(int x0, int y0, int x1, int y1)
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > disp.w) x1 = disp.w;
    if (y1 > disp.h) y1 = disp.h;
    if (x0 >= x1 || y0 >= y1) return;
    rect_t *d = &disp.dirty;
    if (d->x0 >= d->x1) { *d = (rect_t){ x0, y0, x1, y1 }; return; }
    if (x0 < d->x0) d->x0 = x0;
    if (y0 < d->y0) d->y0 = y0;
    if (x1 > d->x1) d->x1 = x1;
    if (y1 > d->y1) d->y1 = y1;
}

void display_add_listener(display_listener_fn fn) { if (nlisteners < (int)ARRAY_SIZE(listeners)) listeners[nlisteners++] = fn; }

void display_frame_done(void)
{
    rect_t d = disp.dirty;
    disp.dirty = (rect_t){ 0, 0, 0, 0 };
    disp.frames++;
    if (d.x0 >= d.x1) return;
    for (int i = 0; i < nlisteners; i++) listeners[i](&disp, d);
}

/* ---- PNG ---- */
static uint32_t crc_table[256];
static void crc_init(void)
{
    for (uint32_t n = 0; n < 256; n++) {
        uint32_t c = n;
        for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_table[n] = c;
    }
}
static uint32_t crc_upd(uint32_t c, const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) c = crc_table[(c ^ b[i]) & 0xFF] ^ (c >> 8);
    return c;
}
static void be32(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }

static void chunk(FILE *f, const char *type, const uint8_t *data, uint32_t len)
{
    uint8_t h[8];
    be32(h, len);
    memcpy(h + 4, type, 4);
    fwrite(h, 1, 8, f);
    if (len) fwrite(data, 1, len, f);
    uint32_t c = crc_upd(0xFFFFFFFFu, (const uint8_t *)type, 4);
    c = crc_upd(c, data, len) ^ 0xFFFFFFFFu;
    be32(h, c);
    fwrite(h, 1, 4, f);
}

int png_write_rgb565(const char *path, const uint16_t *pix, int w, int h, int stride)
{
    if (!crc_table[1]) crc_init();
    size_t row = 1 + (size_t)w * 3, raw_len = row * h;
    uint8_t *raw = malloc(raw_len);
    if (!raw) return -1;
    for (int y = 0; y < h; y++) {
        uint8_t *o = raw + y * row;
        *o++ = 0;
        for (int x = 0; x < w; x++) {
            uint16_t p = pix[y * stride + x];
            uint8_t r5 = p >> 11, g6 = (p >> 5) & 63, b5 = p & 31;
            *o++ = (r5 << 3) | (r5 >> 2);
            *o++ = (g6 << 2) | (g6 >> 4);
            *o++ = (b5 << 3) | (b5 >> 2);
        }
    }
    /* zlib stream of stored blocks (<= 65535 bytes each) */
    size_t nblk = (raw_len + 65534) / 65535, z_len = 2 + raw_len + nblk * 5 + 4;
    uint8_t *z = malloc(z_len), *o = z;
    if (!z) { free(raw); return -1; }
    *o++ = 0x78; *o++ = 0x01;
    uint32_t a = 1, b = 0;
    for (size_t off = 0; off < raw_len;) {
        size_t n = raw_len - off > 65535 ? 65535 : raw_len - off;
        *o++ = off + n == raw_len;
        *o++ = n & 0xFF; *o++ = n >> 8; *o++ = ~n & 0xFF; *o++ = (~n >> 8) & 0xFF;
        memcpy(o, raw + off, n);
        for (size_t i = 0; i < n; i++) { a = (a + raw[off + i]) % 65521; b = (b + a) % 65521; }
        o += n;
        off += n;
    }
    be32(o, (b << 16) | a);
    o += 4;
    FILE *f = fopen(path, "wb");
    if (!f) { free(raw); free(z); return -1; }
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
    fwrite(sig, 1, 8, f);
    uint8_t ihdr[13];
    be32(ihdr, w);
    be32(ihdr + 4, h);
    ihdr[8] = 8; ihdr[9] = 2; ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;
    chunk(f, "IHDR", ihdr, 13);
    chunk(f, "IDAT", z, o - z);
    chunk(f, "IEND", NULL, 0);
    int rc = ferror(f) ? -1 : 0;
    fclose(f);
    free(raw);
    free(z);
    return rc;
}

int display_write_png(const char *path) { return png_write_rgb565(path, disp.pix, disp.w, disp.h, disp.stride); }
