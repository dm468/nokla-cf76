/* test_sublcd.c — outer-display status screen drawing (sublcd_render; the device part needs the phone's fb1).
 * SUBLCD_DUMP=DIR writes the test pictures as raw RGB565 128x160 (DIR/sublcd-N.raw) for a look on the PC. */
#include <stdlib.h>
#include <string.h>
#include "test.h"
#include "sublcd.h"

static uint16_t buf[SUBLCD_W * SUBLCD_H];

static void dump(int n)
{
    const char *d = getenv("SUBLCD_DUMP");
    if (!d) return;
    char p[256];
    snprintf(p, sizeof p, "%s/sublcd-%d.raw", d, n);
    FILE *f = fopen(p, "wb");
    if (f) { fwrite(buf, 2, SUBLCD_W * SUBLCD_H, f); fclose(f); }
}

/* pixels in [x0,x1) x [y0,y1) that are not black */
static int lit(int x0, int y0, int x1, int y1)
{
    int n = 0;
    for (int y = y0; y < y1; y++)
        for (int x = x0; x < x1; x++) n += buf[y * SUBLCD_W + x] != 0;
    return n;
}

static int count_color(uint16_t c, int x0, int y0, int x1, int y1)
{
    int n = 0;
    for (int y = y0; y < y1; y++)
        for (int x = x0; x < x1; x++) n += buf[y * SUBLCD_W + x] == c;
    return n;
}

#define GREEN 0x568B   /* RGB(80, 210, 90) */
#define RED   0xE9E6   /* RGB(235, 60, 50) */

TEST(sublcd_render)
{
    CHECK(sublcd_text_width(1, "00:00") <= SUBLCD_W - 4);           /* widest clock fits */
    CHECK(sublcd_text_width(1, "88:88") <= SUBLCD_W - 4);
    CHECK(sublcd_text_width(0, "ср, 30 сентября") <= SUBLCD_W - 4); /* longest date fits */
    CHECK(sublcd_text_width(0, "EL71") > 20);

    sublcd_info_t in = { .known = 1, .hour = 12, .min = 34, .wday = 1, .mday = 7, .mon = 11, .batt = 57, .chg = 0, .bt = 2 };
    sublcd_render(buf, &in);
    dump(0);
    CHECK_EQ(buf[0], 0);                                             /* black background */
    CHECK_EQ(buf[SUBLCD_W * SUBLCD_H - 1], 0);
    CHECK(lit(40, 140, 88, 160) > 30);                               /* EL71 label bottom */
    CHECK(lit(4, 36, 124, 84) > 800);                                /* big clock */
    CHECK(lit(0, 88, 128, 110) > 100);                               /* date line */
    CHECK_EQ(lit(0, 115, 128, 136), 0);                              /* no charging line */
    int g57 = count_color(GREEN, 90, 0, 128, 20);
    CHECK(g57 > 40);                                                 /* battery cell ~57 % green */
    CHECK(lit(0, 2, 20, 20) > 10);                                   /* Bluetooth icon */

    /* the clock differs between two times */
    uint16_t a[SUBLCD_W * SUBLCD_H];
    memcpy(a, buf, sizeof a);
    in.min = 35;
    sublcd_render(buf, &in);
    CHECK(memcmp(a, buf, sizeof a) != 0);
    CHECK(!memcmp(a, buf, SUBLCD_W * 30 * 2));                       /* top bar unchanged */

    /* low battery: red, smaller fill; no BT icon */
    in.batt = 10; in.bt = 0;
    sublcd_render(buf, &in);
    dump(1);
    CHECK_EQ(lit(0, 2, 20, 20), 0);
    CHECK(count_color(RED, 90, 0, 128, 20) > 0);
    CHECK(count_color(RED, 90, 0, 128, 20) < g57);
    CHECK_EQ(count_color(GREEN, 90, 0, 128, 20), 0);

    /* charging: green cell + bolt, "Зарядка" line */
    in.batt = 100; in.chg = 1; in.bt = 2;
    sublcd_render(buf, &in);
    dump(2);
    CHECK(lit(0, 115, 128, 136) > 50);
    CHECK(count_color(GREEN, 0, 115, 128, 136) > 20);

    /* zone not known yet: --:--, no date */
    in.known = 0;
    sublcd_render(buf, &in);
    dump(3);
    CHECK(lit(4, 36, 124, 84) > 50);
    CHECK_EQ(lit(0, 88, 128, 136), 0);

    /* unknown battery: no percentage text, empty cell */
    in.known = 1; in.batt = -1; in.chg = 0;
    sublcd_render(buf, &in);
    CHECK_EQ(count_color(GREEN, 90, 0, 128, 20), 0);
}

/* mirror mode: EL71 240x320 -> 120x160, exact 2x2 average, 4-pixel black bars */
TEST(sublcd_scale_el71)
{
    static uint16_t src[240 * 320];
    for (int y = 0; y < 320; y++)
        for (int x = 0; x < 240; x++) {
            uint16_t p = 0;
            if (y < 2) p = 0xFFFF;                                   /* white top row */
            else if (y < 4) p = (x & 1) ? 0xF800 : 0x001F;          /* red/blue columns -> average */
            else if (y < 6) p = (y & 1) ? 0x07E0 : 0;               /* green/black lines -> half green */
            else p = (uint16_t)(((x / 2) & 31) << 11 | ((y / 2) & 63) << 5 | ((x + y) / 2 & 31));
            src[y * 240 + x] = p;
        }
    sublcd_scale_el71(buf, src);
    dump(10);
    for (int y = 0; y < 160; y++)
        for (int x = 0; x < 4; x++) { CHECK_EQ(buf[y * 128 + x], 0); CHECK_EQ(buf[y * 128 + 124 + x], 0); }
    CHECK_EQ(buf[4], 0xFFFF);
    CHECK_EQ(buf[123], 0xFFFF);
    CHECK_EQ(buf[128 + 4], (uint16_t)(16 << 11 | 0 << 5 | 16));     /* (31+0+2)>>2*2 = 16 red, 16 blue */
    CHECK_EQ(buf[2 * 128 + 10], (uint16_t)(32 << 5));                /* (63+63+0+0+2)>>2 = 32 green */
    /* a block of 4 identical pixels stays exactly that pixel */
    int ok = 1;
    for (int y = 3; y < 160 && ok; y++)
        for (int x = 0; x < 120; x++) {
            uint16_t a = src[2 * y * 240 + 2 * x];
            if (a == src[2 * y * 240 + 2 * x + 1] && a == src[(2 * y + 1) * 240 + 2 * x] &&
                a == src[(2 * y + 1) * 240 + 2 * x + 1] && buf[y * 128 + 4 + x] != a) { ok = 0; break; }
        }
    CHECK(ok);
}
