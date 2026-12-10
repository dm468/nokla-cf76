/* jpeg_enc.c — baseline JPEG encoder (jpeg_enc.h): YCbCr 4:2:0, float AAN DCT, Annex K Huffman tables. */
#include <string.h>
#include <math.h>
#include "jpeg_enc.h"

static const uint8_t zz[64] = {
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63 };

static const uint8_t q_lum[64] = {
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99 };
static const uint8_t q_chr[64] = {
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99 };

static const uint8_t dc_lum_bits[16] = { 0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t dc_chr_bits[16] = { 0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0 };
static const uint8_t dc_val[12] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
const uint8_t jpeg_ac_lum_bits[16] = { 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d };
const uint8_t jpeg_ac_lum_val[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa };
const uint8_t jpeg_ac_chr_bits[16] = { 0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77 };
const uint8_t jpeg_ac_chr_val[162] = {
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa };

typedef struct { uint16_t code[256]; uint8_t len[256]; } huff_t;

static void huff_build(huff_t *h, const uint8_t *bits, const uint8_t *val)
{
    memset(h, 0, sizeof *h);
    unsigned code = 0, k = 0;
    for (int l = 1; l <= 16; l++) {
        for (int i = 0; i < bits[l - 1]; i++, k++) { h->code[val[k]] = (uint16_t)code++; h->len[val[k]] = (uint8_t)l; }
        code <<= 1;
    }
}

/* tables shared by all calls: built once (idempotent, a race only builds the same values twice) */
static huff_t h_dcl, h_dcc, h_acl, h_acc;
static volatile int tables_ok;

static void tables(void)
{
    if (tables_ok) return;
    huff_build(&h_dcl, dc_lum_bits, dc_val);
    huff_build(&h_dcc, dc_chr_bits, dc_val);
    huff_build(&h_acl, jpeg_ac_lum_bits, jpeg_ac_lum_val);
    huff_build(&h_acc, jpeg_ac_chr_bits, jpeg_ac_chr_val);
    __atomic_store_n(&tables_ok, 1, __ATOMIC_RELEASE);
}

typedef struct {
    uint8_t *o, *end;
    uint32_t acc;
    int n;
    int overflow;
} bw_t;

static inline void put_byte(bw_t *b, uint8_t v)
{
    if (b->o < b->end) *b->o++ = v; else b->overflow = 1;
}

static inline void put_bits(bw_t *b, uint32_t v, int n)
{
    b->acc = (b->acc << n) | (v & ((1u << n) - 1));
    b->n += n;
    while (b->n >= 8) {
        uint8_t c = (uint8_t)(b->acc >> (b->n - 8));
        put_byte(b, c);
        if (c == 0xFF) put_byte(b, 0);
        b->n -= 8;
    }
}

static void flush_bits(bw_t *b)
{
    if (b->n) put_bits(b, 0x7F, 8 - b->n);       /* pad with 1s */
}

static inline int nbits(int v) { int n = 0; if (v < 0) v = -v; while (v) { n++; v >>= 1; } return n; }

/* AAN forward DCT (Arai, Agui, Nakajima; the scale factors are folded into the quantizer, see qf) */
static inline void dct8(float *d0, float *d1, float *d2, float *d3, float *d4, float *d5, float *d6, float *d7)
{
    float t0 = *d0 + *d7, t7 = *d0 - *d7, t1 = *d1 + *d6, t6 = *d1 - *d6;
    float t2 = *d2 + *d5, t5 = *d2 - *d5, t3 = *d3 + *d4, t4 = *d3 - *d4;
    float t10 = t0 + t3, t13 = t0 - t3, t11 = t1 + t2, t12 = t1 - t2;
    *d0 = t10 + t11;
    *d4 = t10 - t11;
    float z1 = (t12 + t13) * 0.707106781f;
    *d2 = t13 + z1;
    *d6 = t13 - z1;
    t10 = t4 + t5; t11 = t5 + t6; t12 = t6 + t7;
    float z5 = (t10 - t12) * 0.382683433f, z2 = t10 * 0.541196100f + z5, z4 = t12 * 1.306562965f + z5, z3 = t11 * 0.707106781f;
    float z11 = t7 + z3, z13 = t7 - z3;
    *d5 = z13 + z2;
    *d3 = z13 - z2;
    *d1 = z11 + z4;
    *d7 = z11 - z4;
}

/* one 8x8 block (level-shifted samples, modified in place) -> quantized zigzag -> Huffman */
static void block(bw_t *b, float *s, const float *qf, int *dc_prev, const huff_t *dc, const huff_t *ac)
{
    int q[64];
    for (int i = 0; i < 64; i += 8) dct8(s + i, s + i + 1, s + i + 2, s + i + 3, s + i + 4, s + i + 5, s + i + 6, s + i + 7);
    for (int i = 0; i < 8; i++) dct8(s + i, s + i + 8, s + i + 16, s + i + 24, s + i + 32, s + i + 40, s + i + 48, s + i + 56);
    for (int i = 0; i < 64; i++) {
        float x = s[i] * qf[i];
        q[i] = (int)(x < 0 ? x - 0.5f : x + 0.5f);
    }
    int diff = q[0] - *dc_prev;
    *dc_prev = q[0];
    int n = nbits(diff);
    put_bits(b, dc->code[n], dc->len[n]);
    if (n) put_bits(b, (uint32_t)(diff < 0 ? diff - 1 : diff), n);
    int run = 0;
    for (int k = 1; k < 64; k++) {
        int v = q[zz[k]];
        if (!v) { run++; continue; }
        while (run > 15) { put_bits(b, ac->code[0xF0], ac->len[0xF0]); run -= 16; }
        int m = nbits(v);
        if (m > 10) { m = 10; v = v < 0 ? -1023 : 1023; }
        int sym = run << 4 | m;
        put_bits(b, ac->code[sym], ac->len[sym]);
        put_bits(b, (uint32_t)(v < 0 ? v - 1 : v), m);
        run = 0;
    }
    if (run) put_bits(b, ac->code[0], ac->len[0]);
}

static void put16(bw_t *b, unsigned v) { put_byte(b, (uint8_t)(v >> 8)); put_byte(b, (uint8_t)v); }

static void dht(bw_t *b, int cls_id, const uint8_t *bits, const uint8_t *val, int nval)
{
    put16(b, 0xFFC4);
    put16(b, 2 + 1 + 16 + nval);
    put_byte(b, (uint8_t)cls_id);
    for (int i = 0; i < 16; i++) put_byte(b, bits[i]);
    for (int i = 0; i < nval; i++) put_byte(b, val[i]);
}

size_t jpeg_enc_bound(int w, int h)
{
    /* worst case per 8x8 block (every coefficient at 10+16 bits, every byte stuffed) is far below 384 bytes */
    size_t blocks = (size_t)((w + 15) / 16) * ((h + 15) / 16) * 6;
    return 1024 + blocks * 384;
}

size_t jpeg_enc_rgb565(const uint16_t *pix, int w, int h, int stride, int quality, uint8_t *out, size_t cap)
{
    if (w < 1 || h < 1 || w > 65535 || h > 65535) return 0;
    tables();
    if (quality < 1) quality = 1;
    if (quality > 100) quality = 100;
    int sc = quality < 50 ? 5000 / quality : 200 - 2 * quality;
    uint8_t ql[64], qc[64];
    float qfl[64], qfc[64];
    for (int i = 0; i < 64; i++) {
        int a = (q_lum[i] * sc + 50) / 100, c = (q_chr[i] * sc + 50) / 100;
        ql[i] = (uint8_t)(a < 1 ? 1 : a > 255 ? 255 : a);
        qc[i] = (uint8_t)(c < 1 ? 1 : c > 255 ? 255 : c);
        static const float aasf[8] = { 1.0f, 1.387039845f, 1.306562965f, 1.175875602f, 1.0f, 0.785694958f, 0.541196100f, 0.275899379f };
        float sc8 = aasf[i >> 3] * aasf[i & 7] * 8.0f;
        qfl[i] = 1.0f / (ql[i] * sc8);
        qfc[i] = 1.0f / (qc[i] * sc8);
    }
    bw_t b = { out, out + cap, 0, 0, 0 };
    put16(&b, 0xFFD8);
    static const uint8_t app0[18] = { 0xFF, 0xE0, 0, 16, 'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0 };
    for (int i = 0; i < 18; i++) put_byte(&b, app0[i]);
    put16(&b, 0xFFDB);
    put16(&b, 2 + 2 * 65);
    put_byte(&b, 0);
    for (int i = 0; i < 64; i++) put_byte(&b, ql[zz[i]]);
    put_byte(&b, 1);
    for (int i = 0; i < 64; i++) put_byte(&b, qc[zz[i]]);
    put16(&b, 0xFFC0);
    put16(&b, 17);
    put_byte(&b, 8);
    put16(&b, (unsigned)h);
    put16(&b, (unsigned)w);
    put_byte(&b, 3);
    put_byte(&b, 1); put_byte(&b, 0x22); put_byte(&b, 0);
    put_byte(&b, 2); put_byte(&b, 0x11); put_byte(&b, 1);
    put_byte(&b, 3); put_byte(&b, 0x11); put_byte(&b, 1);
    dht(&b, 0x00, dc_lum_bits, dc_val, 12);
    dht(&b, 0x10, jpeg_ac_lum_bits, jpeg_ac_lum_val, 162);
    dht(&b, 0x01, dc_chr_bits, dc_val, 12);
    dht(&b, 0x11, jpeg_ac_chr_bits, jpeg_ac_chr_val, 162);
    put16(&b, 0xFFDA);
    put16(&b, 12);
    put_byte(&b, 3);
    put_byte(&b, 1); put_byte(&b, 0x00);
    put_byte(&b, 2); put_byte(&b, 0x11);
    put_byte(&b, 3); put_byte(&b, 0x11);
    put_byte(&b, 0); put_byte(&b, 63); put_byte(&b, 0);

    int dy = 0, dcb = 0, dcr = 0;
    float Y[4][64], Cb[64], Cr[64];
    for (int my = 0; my < h; my += 16) {
        for (int mx = 0; mx < w; mx += 16) {
            float cbs[16][16], crs[16][16];
            for (int y = 0; y < 16; y++) {
                int sy = my + y < h ? my + y : h - 1;
                const uint16_t *row = pix + (size_t)sy * stride;
                for (int x = 0; x < 16; x++) {
                    int sx = mx + x < w ? mx + x : w - 1;
                    uint16_t p = row[sx];
                    int r5 = p >> 11, g6 = (p >> 5) & 63, b5 = p & 31;
                    float r = (float)((r5 << 3) | (r5 >> 2)), g = (float)((g6 << 2) | (g6 >> 4)), bl = (float)((b5 << 3) | (b5 >> 2));
                    Y[(y >> 3) * 2 + (x >> 3)][(y & 7) * 8 + (x & 7)] = 0.299f * r + 0.587f * g + 0.114f * bl - 128.0f;
                    cbs[y][x] = -0.168736f * r - 0.331264f * g + 0.5f * bl;
                    crs[y][x] = 0.5f * r - 0.418688f * g - 0.081312f * bl;
                }
            }
            for (int y = 0; y < 8; y++)
                for (int x = 0; x < 8; x++) {
                    Cb[y * 8 + x] = 0.25f * (cbs[2 * y][2 * x] + cbs[2 * y][2 * x + 1] + cbs[2 * y + 1][2 * x] + cbs[2 * y + 1][2 * x + 1]);
                    Cr[y * 8 + x] = 0.25f * (crs[2 * y][2 * x] + crs[2 * y][2 * x + 1] + crs[2 * y + 1][2 * x] + crs[2 * y + 1][2 * x + 1]);
                }
            for (int i = 0; i < 4; i++) block(&b, Y[i], qfl, &dy, &h_dcl, &h_acl);
            block(&b, Cb, qfc, &dcb, &h_dcc, &h_acc);
            block(&b, Cr, qfc, &dcr, &h_dcc, &h_acc);
            if (b.overflow) return 0;
        }
    }
    flush_bits(&b);
    put16(&b, 0xFFD9);
    if (b.overflow) return 0;
    return (size_t)(b.o - out);
}
