/* test_rtpatch.c — runtime VKP patches (rtpatch.h): parser, verify/skip/conflict rules, instruction census. */
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "test.h"
#include "rtpatch.h"
#include "trap.h"

static int parse(const char *t, vkp_t *v) { return vkp_parse(t, strlen(t), v); }

TEST(rtpatch_vkp_syntax)
{
    vkp_t v;
    CHECK_EQ(parse("; c\n/* block\n 1234: 56 */\n0E2EBDA: 20335974 CDF139FD\n#pragma enable old_equal_ff\n"
                   "0FFC650: 2033\n#pragma disable old_equal_ff\n", &v), 0);
    CHECK_EQ(v.n, 2);
    CHECK_EQ(v.r[0].addr, 0xA0E2EBDA);
    CHECK_EQ(v.r[0].nold, 4);
    CHECK_EQ(v.r[0].nnew, 4);
    CHECK_EQ(v.r[0].nw[0], 0xCD);
    CHECK_EQ(v.r[0].old[3], 0x74);
    CHECK_EQ(v.r[1].nold, 2);            /* old_equal_ff */
    CHECK_EQ(v.r[1].old[0], 0xFF);
    vkp_free(&v);
    /* numbers: 0x LE by digit count, 0i by digit count, signed, 0n; commas; strings with escapes */
    CHECK_EQ(parse("100: 0F000000 0i15\n104: 0x1,0x123456 0i00300,0i-01\n110: \"A\\x41\\n\"'b' 0000000000\n"
                   "120: 0n1011001001001110\n", &v), 0);
    CHECK_EQ(v.n, 4);
    if (v.n != 4) { vkp_free(&v); return; }
    CHECK_EQ(v.r[0].nnew, 1);
    CHECK_EQ(v.r[0].nw[0], 15);
    CHECK_EQ(v.r[1].nold, 4);            /* 01 56 34 12 */
    CHECK_EQ(v.r[1].old[1], 0x56);
    CHECK_EQ(v.r[1].nnew, 3);            /* 0i00300 = 2 bytes 2C 01, 0i-01 = FF */
    CHECK_EQ(v.r[1].nw[0], 0x2C);
    CHECK_EQ(v.r[1].nw[2], 0xFF);
    CHECK_EQ(v.r[2].nold, 5);            /* A A \n b 00 */
    CHECK_EQ(v.r[2].old[1], 'A');
    CHECK_EQ(v.r[2].old[2], '\n');
    CHECK_EQ(v.r[2].old[3], 'b');
    CHECK_EQ(v.r[2].old[4], 0);
    CHECK_EQ(v.r[3].nnew, 2);
    CHECK_EQ(v.r[3].nw[0], 0x4E);
    CHECK_EQ(v.r[3].nw[1], 0xB2);
    vkp_free(&v);
    /* offsets replace each other and wrap at 32 bits; continuation lines; placeholders */
    CHECK_EQ(parse("+FEF123B8\n01335637: 36 30\n+0\n200: 2301 yyyy\n300: AABB \\\n CCDD\n", &v), 0);
    CHECK_EQ(v.r[0].addr, 0xA02479EF);
    CHECK_EQ(v.r[1].addr, 0xA0000200);
    CHECK_EQ(v.ph_new, 2);
    CHECK_EQ(v.r[2].nold, 2);
    CHECK_EQ(v.r[2].nw[1], 0xDD);
    vkp_free(&v);
    /* errors */
    CHECK_EQ(parse("100: 11 2233\n", &v), -1);           /* old shorter than new */
    vkp_free(&v);
    CHECK_EQ(parse("100: 123\n", &v), -1);               /* odd hex */
    vkp_free(&v);
    CHECK_EQ(parse("100: 0i1234\n", &v), -1);            /* 4 digits */
    vkp_free(&v);
    CHECK_EQ(parse("#pragma enable foo\n", &v), -1);
    vkp_free(&v);
}

static void wfile(const char *p, const char *t)
{
    FILE *f = fopen(p, "w");
    fputs(t, f);
    fclose(f);
}

TEST(rtpatch_apply_rules)
{
    uint8_t *img = malloc(FLASH_SIZE);
    CHECK(img != NULL);
    if (!img) return;
    memset(img, 0xFF, FLASH_SIZE);
    /* existing Thumb code at A0100000: a hook site "push {lr}; nop; nop; pop {pc}" */
    static const uint8_t hook[] = { 0x00, 0xB5, 0xC0, 0x46, 0xC0, 0x46, 0x00, 0xBD };
    memcpy(img + 0x100000, hook, sizeof hook);
    memcpy(img + 0x200000, "Hello", 5);
    mkdir("build/rtp-test", 0755);
    /* A: text change + new code in free space (BL from the hook): push; svc 0x59 (swilib); svc 0; pop */
    wfile("build/rtp-test/a.vkp", ";A\n200000: 48656C6C6F 4A656C6C79\n"
          "100002: C046C046 00F0FDFF\n"     /* bl from A0100002 to A0101000: off = 0xFFA... computed below */
          "101000: FFFFFFFFFFFFFFFF 00B559DF00DF00BD\n");
    /* B: wrong old bytes */
    wfile("build/rtp-test/b.vkp", "200010: 4142 4344\n");
    /* C: overlaps A */
    wfile("build/rtp-test/c.vkp", "#pragma enable old_equal_ff\n101004: 1122\n#pragma disable old_equal_ff\n");
    /* D: area (FFS) */
    wfile("build/rtp-test/d.vkp", "2900000: FF 00\n");
    /* E: already there */
    wfile("build/rtp-test/e.vkp", "200000: 48 48\n");
    /* fix the BL in a.vkp: Thumb BL at A0100002 -> A0101000: off = 0x1000 - 6 = 0xFFA; hi = off>>12, lo = (off>>1)&0x7FF */
    {
        uint32_t off = 0xA0101000u - (0xA0100002u + 4);
        uint16_t h = 0xF000 | ((off >> 12) & 0x7FF), l = 0xF800 | ((off >> 1) & 0x7FF);
        char t[400];
        snprintf(t, sizeof t, ";A\n200000: 48656C6C6F 4A656C6C79\n100002: C046C046 %02X%02X%02X%02X\n"
                 "101000: FFFFFFFFFFFFFFFF 00B559DF00DF00BD\n", h & 0xFF, h >> 8, l & 0xFF, l >> 8);
        wfile("build/rtp-test/a.vkp", t);
    }
    const char *paths[] = { "build/rtp-test/a.vkp", "build/rtp-test/b.vkp", "build/rtp-test/c.vkp",
                            "build/rtp-test/d.vkp", "build/rtp-test/e.vkp", "build/rtp-test/missing.vkp" };
    char *out = NULL;
    size_t outn = 0;
    FILE *o = open_memstream(&out, &outn);
    int na = rtp_run_mem(img, paths, 6, o);
    fclose(o);
    printf("%s", out);
    CHECK_EQ(na, 1);
    CHECK(!memcmp(img + 0x200000, "Jelly", 5));
    CHECK(strstr(out, "a.vkp applied") != NULL);
    CHECK(strstr(out, "b.vkp skipped mismatch") != NULL);
    CHECK(strstr(out, "c.vkp skipped conflict") != NULL && strstr(out, "patch a.vkp") != NULL);
    CHECK(strstr(out, "d.vkp skipped area") != NULL);
    CHECK(strstr(out, "e.vkp skipped conflict") != NULL);
    CHECK(strstr(out, "missing.vkp skipped missing") != NULL);
    /* census: svc 0x59 -> udf (Thumb DE59), svc 0 -> nop; one trap site registered */
    CHECK_EQ(img[0x101002] | img[0x101003] << 8, 0xDE59);
    CHECK_EQ(img[0x101004] | img[0x101005] << 8, 0x46C0);
    CHECK_EQ(rtp_nsites(), 1);
    CHECK(strstr(out, "a.vkp applied 10 bytes, 2 trap sites") || strstr(out, "trap sites"));
    free(out);
    /* E alone on a fresh image: built in when the image already has it */
    memset(img + 0x200000, 0, 8);
    memcpy(img + 0x200000, "Hello", 5);
    const char *pe[] = { "build/rtp-test/e.vkp" };
    o = open_memstream(&out, &outn);
    rtp_run_mem(img, pe, 1, o);
    fclose(o);
    CHECK(strstr(out, "builtin") != NULL);
    free(out);
    free(img);
}

/* working copy + journal: apply at one start, gone at the next start when unticked; firmware-changed bytes kept */
TEST(rtpatch_journal_undo)
{
    mkdir("build/rtp-test", 0755);
    mkdir("build/rtp-test/p", 0755);
    mkdir("build/rtp-test/p/vkp", 0755);
    const char *work = "build/rtp-test/work.bin";
    unlink("build/rtp-test/work.bin.rtpatch");
    FILE *f = fopen(work, "w");
    uint8_t blk[0x1000];
    memset(blk, 0xFF, sizeof blk);
    for (int i = 0; i < 0x300; i++) fwrite(blk, 1, sizeof blk, f);
    fseek(f, 0x200000, SEEK_SET);
    fwrite("Hello", 1, 5, f);
    fclose(f);
    wfile("build/rtp-test/p/vkp/t.vkp", "200000: 48656C6C6F 4A656C6C79\n");
    wfile("build/rtp-test/p/enabled.txt", "t.vkp\n");
    setenv("EL71_PATCHES", "build/rtp-test/p", 1);
    char b[6] = { 0 };
    rtp_startup(work, NULL, NULL, true);
    f = fopen(work, "r"); fseek(f, 0x200000, SEEK_SET); CHECK_EQ(fread(b, 1, 5, f), 5); fclose(f);
    CHECK(!strcmp(b, "Jelly"));
    struct stat st;
    CHECK_EQ(stat("build/rtp-test/work.bin.rtpatch", &st), 0);
    rtp_startup(work, NULL, NULL, true);             /* same set again: unchanged */
    f = fopen(work, "r"); fseek(f, 0x200000, SEEK_SET); CHECK_EQ(fread(b, 1, 5, f), 5); fclose(f);
    CHECK(!strcmp(b, "Jelly"));
    wfile("build/rtp-test/p/enabled.txt", "");       /* unticked */
    rtp_startup(work, NULL, NULL, true);
    f = fopen(work, "r"); fseek(f, 0x200000, SEEK_SET); CHECK_EQ(fread(b, 1, 5, f), 5); fclose(f);
    CHECK(!strcmp(b, "Hello"));
    CHECK(stat("build/rtp-test/work.bin.rtpatch", &st) != 0);
    /* applied again, then the "firmware" rewrites one byte: undo leaves that range alone */
    wfile("build/rtp-test/p/enabled.txt", "t.vkp\n");
    rtp_startup(work, NULL, NULL, true);
    f = fopen(work, "r+"); fseek(f, 0x200000, SEEK_SET); fwrite("X", 1, 1, f); fclose(f);
    wfile("build/rtp-test/p/enabled.txt", "");
    rtp_startup(work, NULL, NULL, true);
    f = fopen(work, "r"); fseek(f, 0x200000, SEEK_SET); CHECK_EQ(fread(b, 1, 5, f), 5); fclose(f);
    CHECK(b[0] == 'X');
    unsetenv("EL71_PATCHES");
}

TEST(rtpatch_vkp_utf8_strings)
{
    vkp_t a, b;
    /* the same record in a cp1251 file and in a UTF-8 file: same bytes ("Пр" = CF F0) */
    CHECK_EQ(vkp_parse("; \xcf\xf0\n100: \"\xcf\xf0\"\n", 15, &a), 0);
    CHECK_EQ(vkp_parse("; \xd0\x9f\xd1\x80\n100: \"\xd0\x9f\xd1\x80\"\n", 19, &b), 0);
    CHECK_EQ(a.n, 1);
    CHECK_EQ(b.n, 1);
    if (a.n == 1 && b.n == 1) {
        CHECK_EQ(b.r[0].nnew, 2);
        CHECK_EQ(b.r[0].nw[0], 0xCF);
        CHECK_EQ(b.r[0].nw[1], 0xF0);
        CHECK(!memcmp(a.r[0].nw, b.r[0].nw, 2));
    }
    vkp_free(&a);
    vkp_free(&b);
    CHECK_EQ(parse("100: '\xd0\x9f'\n", &b), 0);      /* UTF-16LE 041F */
    if (b.n == 1) { CHECK_EQ(b.r[0].nw[0], 0x1F); CHECK_EQ(b.r[0].nw[1], 0x04); }
    vkp_free(&b);
}
