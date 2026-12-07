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
