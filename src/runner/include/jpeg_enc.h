/* jpeg_enc.h — small baseline JPEG encoder (src/jpeg_enc.c) for the screen recorder (dev/rsvc_ovl.c: MJPEG AVI).
 * YCbCr 4:2:0, standard (Annex K) Huffman tables written into every frame (DHT: AVI MJPEG players need no
 * implicit tables), IJG quality scaling, JFIF APP0.  Pure code, no state between calls: any thread. */
#pragma once
#include <stddef.h>
#include <stdint.h>

/* RGB565 w x h (any size >= 1, rows stride pixels apart) -> JPEG in out[0..cap).  quality 1..100.
 * Returns the JPEG size, or 0 if cap is too small (jpeg_enc_bound() is always enough). */
size_t jpeg_enc_rgb565(const uint16_t *pix, int w, int h, int stride, int quality, uint8_t *out, size_t cap);
size_t jpeg_enc_bound(int w, int h);

/* exposed for tests: the Annex K tables (bits[16] + values) */
extern const uint8_t jpeg_ac_lum_bits[16], jpeg_ac_lum_val[162], jpeg_ac_chr_bits[16], jpeg_ac_chr_val[162];
