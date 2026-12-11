/* tests/test_mmcfs.c — drive 4:\ as Linux files (dev/mmc_fs.c): the dispatcher operations on a host folder, with the
 * payloads / replies / DIR_ENTRY / FSTATS / WSHDR laid out in guest RAM as the firmware does. */
#define _GNU_SOURCE
#include <dirent.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include "test.h"
#include "mmc_fs.h"

#define P    0xA8C40000u                /* payload */
#define R    0xA8C40100u                /* reply */
#define S1   0xA8C40200u                /* char path 1 */
#define S2   0xA8C40300u                /* char path 2 */
#define WS   0xA8C40400u                /* WSHDR, body at WS+0x20 */
#define DE   0xA8C41000u                /* DIR_ENTRY */
#define ST   0xA8C42000u                /* FSTATS */
#define BUF  0xA8C50000u                /* 128 KB */
#define BUF2 0xA8C70000u

static void w32(uint32_t a, uint32_t v) { *(volatile uint32_t *)(uintptr_t)a = v; }
static void w16(uint32_t a, uint16_t v) { *(volatile uint16_t *)(uintptr_t)a = v; }
static uint32_t r32(uint32_t a) { return *(volatile uint32_t *)(uintptr_t)a; }
static uint16_t r16(uint32_t a) { return *(volatile uint16_t *)(uintptr_t)a; }
static void cstr(uint32_t a, const char *s) { strcpy((char *)(uintptr_t)a, s); }
static uint32_t err_, val_;

/* op with payload words a1..a4 (cookie 0x1234) */
static void op(unsigned o, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t a4)
{
    w32(P, 0x1234); w32(P + 4, a1); w32(P + 8, a2); w32(P + 12, a3); w32(P + 16, a4);
    memset((void *)(uintptr_t)R, 0xEE, 12);
    CHECK_EQ(mmc_fs_test_op(o, P, R), 1);
    CHECK_EQ(r32(R), 0x1234);
    err_ = r16(R + 4);
    val_ = r32(R + 8);
}
static void open_(const char *path, unsigned fl, unsigned mode)
{
    cstr(S1, path);
    w32(P + 12, fl | mode << 16);                         /* u16 flags at +0xC, u16 mode at +0xE */
    w32(P, 0x1234); w32(P + 4, S1); w32(P + 8, 0);
    CHECK_EQ(mmc_fs_test_op(5, P, R), 1);
    err_ = r16(R + 4);
    val_ = r32(R + 8);
}
static void pathop(unsigned o, const char *path) { cstr(S1, path); op(o, S1, 0, 0, 0); }
static void wshdr(const uint16_t *w, int n)
{
    w32(WS, WS + 0x20); w16(WS + 0x10, 0x81);
    w16(WS + 0x20, (uint16_t)n);
    for (int i = 0; i < n; i++) w16(WS + 0x22 + 2 * i, w[i]);
}
static void de_init(void)
{
    memset((void *)(uintptr_t)DE, 0xCC, 0x400);          /* the firmware's callers leave it uninitialised */
}
static bool ws_is(uint32_t ws, const char *ascii)
{
    uint32_t b = r32(ws);
    unsigned n = r16(b);
    if (n != strlen(ascii)) return false;
    for (unsigned i = 0; i < n; i++) if (r16(b + 2 + 2 * i) != (uint8_t)ascii[i]) return false;
    return true;
}

TEST(mmcfs_ops)
{
    char dir[] = "build/mmcfs-test-XXXXXX";
    CHECK(mkdtemp(dir) != NULL);
    CHECK_EQ(mmc_fs_test_attach(dir), 0);
    char hp[300];

    /* mkdir, exists, mkdir in a missing folder */
    pathop(0, "4:\\ZBin");                 CHECK_EQ(err_, 0); CHECK_EQ(val_, 1);
    pathop(0, "4:\\zbin");                 CHECK_EQ(err_, 0x11); CHECK_EQ(val_, 0);
    pathop(0, "4:\\No\\Sub");              CHECK_EQ(err_, 0x65);
    pathop(0x12, "4:\\ZBIN\\");            CHECK_EQ(err_, 0); CHECK_EQ(val_, 1);   /* isdir, trailing '\', any case */

    /* create + write 100000 bytes in 3 calls, close */
    for (unsigned i = 0; i < 100000; i++) ((uint8_t *)(uintptr_t)BUF)[i] = (uint8_t)(i * 7 + (i >> 9));
    open_("4:\\ZBin\\Test.TXT", 0x301, 0x180);           CHECK_EQ(err_, 0); CHECK_EQ(val_, 0);
    int h = (int)val_;
    op(0x1B, (uint32_t)h, BUF, 40000, 0);                 CHECK_EQ(err_, 0); CHECK_EQ(val_, 40000);
    op(0x1A, (uint32_t)h, BUF + 40000, 60000, 0);         CHECK_EQ(err_, 0); CHECK_EQ(val_, 60000);   /* 16-bit variant */
    op(0x0A, (uint32_t)h, ST, 0, 0);                      CHECK_EQ(err_, 0); CHECK_EQ(r32(ST + 4), 100000);
    CHECK_EQ(r32(ST) & 0xC000, 0x8000);
    op(0x06, (uint32_t)h, 0, 0, 0);                        CHECK_EQ(err_, 0); CHECK_EQ(val_ & 0xFFFF, 0);
    op(0x06, (uint32_t)h, 0, 0, 0);                        CHECK_EQ(err_, 9);
    snprintf(hp, sizeof hp, "%s/ZBin/Test.TXT", dir);
    struct stat sb;
    CHECK(!stat(hp, &sb) && sb.st_size == 100000);

    /* read back case-insensitively, seek, EOF */
    open_("4:\\zbin\\TEST.txt", 0, 0);                    CHECK_EQ(err_, 0);
    h = (int)val_;
    memset((void *)(uintptr_t)BUF2, 0, 100000);
    op(0x0D, (uint32_t)h, BUF2, 0x20000, 0);              CHECK_EQ(err_, 0); CHECK_EQ(val_, 100000);
    CHECK(!memcmp((void *)(uintptr_t)BUF, (void *)(uintptr_t)BUF2, 100000));
    op(0x10, (uint32_t)h, (uint32_t)-1000, 2, ST);        CHECK_EQ(err_, 0); CHECK_EQ(val_, 99000); CHECK_EQ(r16(ST), 0);
    op(0x10, (uint32_t)h, (uint32_t)-1, 0, ST);           CHECK(err_ != 0); CHECK_EQ(val_, 0xFFFFFFFFu); CHECK_EQ(r16(ST), 1);
    op(0x1B, (uint32_t)h, BUF, 10, 0);                    CHECK(err_ != 0);   /* read-only handle */
    op(0x06, (uint32_t)h, 0, 0, 0);                        CHECK_EQ(err_, 0);

    /* open errors */
    open_("4:\\ZBin\\none.txt", 0, 0);                    CHECK_EQ(err_, 2); CHECK_EQ(val_, 0xFFFF);
    open_("4:\\Nope\\none.txt", 0x101, 0x180);            CHECK_EQ(err_, 0x65);
    open_("4:\\ZBin\\Test.txt", 0x501, 0x180);            CHECK_EQ(err_, 0x11);   /* create exclusive */
    open_("4:\\ZBin\\*.txt", 0, 0);                       CHECK_EQ(err_, 0x67);
    open_("4:\\ZBin\\.\\x", 0, 0);                        CHECK_EQ(err_, 0x66);
    open_("4:\\ZBin\\..\\x", 0, 0);                       CHECK_EQ(err_, 0x66);
    open_("4:\\ZBin", 0, 0);                              CHECK_EQ(err_, 0xD);
    open_("4:\\ZBin\\a.txt", 0x200, 0);                   CHECK_EQ(err_, 0xD);    /* truncate read-only */

    /* stat by path, attributes */
    cstr(S1, "4:\\ZBin\\Test.TXT"); op(0x09, S1, 0, ST, 0);
    CHECK_EQ(err_, 0); CHECK_EQ(r32(ST + 4), 100000); CHECK_EQ(r32(ST), 0x8080); CHECK_EQ(r16(ST + 0x18), 0x20);
    CHECK_EQ(r32(ST + 8), 0x200);
    cstr(S1, "4:\\ZBin"); op(0x09, S1, 0, ST, 0);         CHECK_EQ(err_, 0); CHECK_EQ(r32(ST), 0x4080);
    cstr(S1, "4:\\ZBin\\Test.TXT"); op(0x15, S1, 0, ST, 0); CHECK_EQ(err_, 0); CHECK_EQ(*(uint8_t *)(uintptr_t)ST, 0x20);
    pathop(0x12, "4:\\ZBin\\Test.TXT");                   CHECK_EQ(err_, 0); CHECK_EQ(val_, 0);
    pathop(0x12, "4:\\Nothing");                          CHECK_EQ(err_, 2); CHECK_EQ(val_, 0);
    cstr(S1, "4:\\ZBin\\Test.TXT"); op(0x08, S1, 0, 0x21, 0); CHECK_EQ(err_, 0); CHECK_EQ(val_, 1);   /* read-only */
    open_("4:\\ZBin\\Test.TXT", 2, 0);                    CHECK_EQ(err_, 0xD);
    pathop(0x0B, "4:\\ZBin\\Test.TXT");                   CHECK_EQ(err_, 0xD);
    cstr(S1, "4:\\ZBin\\Test.TXT"); op(0x08, S1, 0, 0x20, 0); CHECK_EQ(err_, 0);

    /* names: cp1252 char, 0x1F + UTF-8 char, UTF-16 WSHDR */
    pathop(0, "4:\\caf\xE9");                             CHECK_EQ(err_, 0);
    snprintf(hp, sizeof hp, "%s/caf\xC3\xA9", dir);       CHECK(!stat(hp, &sb) && S_ISDIR(sb.st_mode));
    pathop(0, "4:\\\x1F\xD0\xBF\xD0\xB0\xD0\xBF\xD0\xBA\xD0\xB0\\");   /* "папка" */
    CHECK_EQ(err_, 0);
    snprintf(hp, sizeof hp, "%s/\xD0\xBF\xD0\xB0\xD0\xBF\xD0\xBA\xD0\xB0", dir);
    CHECK(!stat(hp, &sb) && S_ISDIR(sb.st_mode));
    static const uint16_t wpath[] = { '4', ':', '\\', 0x41F, 0x430, 0x43F, 0x43A, 0x430, '\\', 'f', '.', 't', 'x', 't' };
    wshdr(wpath, 14);
    w32(P + 12, 0x101 | 0x180u << 16); w32(P, 0x1234); w32(P + 4, 0); w32(P + 8, WS);   /* "4:\Папка\f.txt" */
    CHECK_EQ(mmc_fs_test_op(5, P, R), 1); CHECK_EQ(r16(R + 4), 0);
    op(0x06, r32(R + 8), 0, 0, 0);                        CHECK_EQ(err_, 0);
    snprintf(hp, sizeof hp, "%s/\xD0\xBF\xD0\xB0\xD0\xBF\xD0\xBA\xD0\xB0/f.txt", dir);   /* found the existing folder */
    CHECK(!stat(hp, &sb));

    /* FindFirst (char): ZBin\*.txt */
    de_init();
    cstr(S1, "4:\\ZBin\\*.txt");
    op(0x02, DE, S1, 0, 0);                               CHECK_EQ(err_, 0); CHECK_EQ(val_, 1);
    CHECK(!strcmp((char *)(uintptr_t)(DE + 0xB5), "Test.TXT"));
    CHECK(!strcmp((char *)(uintptr_t)(DE + 0x34), "4:\\ZBin"));
    CHECK(ws_is(DE, "4:\\ZBin")); CHECK(ws_is(DE + 0x14, "Test.TXT"));
    CHECK_EQ(r32(DE + 0x28), 100000); CHECK_EQ(r16(DE + 0x2C), 0x20); CHECK_EQ(r16(DE + 0x32), 4);
    CHECK(r16(DE + 0x30) != 0);                           /* FAT date */
    op(0x03, DE, 0, 0, 0);                                CHECK_EQ(err_, 0); CHECK_EQ(val_, 0);
    op(0x04, DE, 0, 0, 0);                                CHECK_EQ(err_, 0);
    op(0x04, DE, 0, 0, 0);                                CHECK_EQ(err_, 0x16);
    cstr(S1, "4:\\ZBin\\*.elf");
    op(0x02, DE, S1, 0, 0);                               CHECK_EQ(err_, 0); CHECK_EQ(val_, 0);
    CHECK_EQ(r32(DE + 0x13C), 0);
    /* root "*.*" (char): 4 entries, Cyrillic as 0x1F + UTF-8, cp1252 as one byte, folder "4:" */
    de_init();
    cstr(S1, "4:\\*.*");
    op(0x02, DE, S1, 0, 0);
    int n = 0, cyr = 0, cafe = 0;
    while (val_ == 1 && n < 10) {
        n++;
        const char *nm = (const char *)(uintptr_t)(DE + 0xB5);
        if (!strcmp(nm, "\x1F\xD0\xBF\xD0\xB0\xD0\xBF\xD0\xBA\xD0\xB0")) cyr++;
        if (!strcmp(nm, "caf\xE9")) cafe++;
        CHECK(!strcmp((char *)(uintptr_t)(DE + 0x34), "4:"));
        CHECK(r16(DE + 0x2C) & 0x10);
        op(0x03, DE, 0, 0, 0);
    }
    CHECK_EQ(n, 3); CHECK_EQ(cyr, 1); CHECK_EQ(cafe, 1);
    op(0x04, DE, 0, 0, 0);                                CHECK_EQ(err_, 0);
    /* unicode FindFirst: no char names */
    static const uint16_t wfind[] = { '4', ':', '\\', 'z', '*' };
    de_init();
    wshdr(wfind, 5);
    op(0x02, DE, 0, WS, 0);                               CHECK_EQ(val_, 1);
    CHECK(ws_is(DE + 0x14, "ZBin")); CHECK_EQ(*(uint8_t *)(uintptr_t)(DE + 0xB5), 0);
    op(0x04, DE, 0, 0, 0);

    /* move, unlink, rmdir */
    cstr(S1, "4:\\ZBin\\Test.TXT"); cstr(S2, "4:\\ZBin\\Moved.bin");
    op(0x07, S1, 0, S2, 0);                               CHECK_EQ(err_, 0); CHECK_EQ(val_, 1);
    pathop(0x0B, "4:\\ZBin\\Test.TXT");                   CHECK_EQ(err_, 2);
    cstr(S1, "4:\\ZBin\\moved.bin"); cstr(S2, "4:\\caf\xE9");
    op(0x07, S1, 0, S2, 0);                               CHECK_EQ(err_, 0x11);
    cstr(S1, "4:\\ZBin\\moved.bin"); cstr(S2, "4:\\ZBin\\MOVED.BIN");   /* case only */
    op(0x07, S1, 0, S2, 0);                               CHECK_EQ(err_, 0);
    snprintf(hp, sizeof hp, "%s/ZBin/MOVED.BIN", dir);    CHECK(!stat(hp, &sb));
    pathop(0x01, "4:\\ZBin");                             CHECK_EQ(err_, 0xD);
    pathop(0x0B, "4:\\ZBin\\Moved.bin");                  CHECK_EQ(err_, 0); CHECK_EQ(val_, 1);
    pathop(0x01, "4:\\ZBin");                             CHECK_EQ(err_, 0); CHECK_EQ(val_, 1);

    /* handles 0..24, then too many */
    int hs[26], k;
    for (k = 0; k < 26; k++) {
        char nm[40];
        snprintf(nm, sizeof nm, "4:\\f%d.dat", k);
        open_(nm, 0x101, 0x180);
        hs[k] = (int)(err_ ? -1 : val_);
        if (err_) break;
    }
    CHECK_EQ(k, 25); CHECK_EQ(err_, 0x18);
    for (int i = 0; i < 25; i++) op(0x06, (uint32_t)hs[i], 0, 0, 0);
    for (int i = 0; i < 25; i++) { char nm[40]; snprintf(nm, sizeof nm, "4:\\f%d.dat", i); pathop(0x0B, nm); CHECK_EQ(err_, 0); }

    /* free space */
    op(0x11, 4, 0, 0, 0);                                 CHECK_EQ(err_, 0); CHECK(val_ > 0);
    {   /* saturation (signed compare in the firmware: never 0xFFFFFFFF = -1), SDHC v1.5 16-byte units above 2 GB */
        bool big;
        CHECK_EQ(mmc_fs_free_value(1000000ull, false, &big), 1000000u); CHECK(!big);
        CHECK_EQ(mmc_fs_free_value(0x7FFFFFFFull, true, &big), 0x7FFFFFFFu); CHECK(!big);
        CHECK_EQ(mmc_fs_free_value(3ull << 30, false, &big), 0x7FFFFFFFu); CHECK(!big);
        CHECK_EQ(mmc_fs_free_value(3ull << 30, true, &big), (uint32_t)((3ull << 30) >> 4)); CHECK(big);
        CHECK_EQ(mmc_fs_free_value(16ull << 30, true, &big), (uint32_t)((16ull << 30) >> 4)); CHECK(big);
        CHECK_EQ(mmc_fs_free_value(162ull << 30, true, &big), 0x7FFFFFFFu); CHECK(big);
        CHECK_EQ(mmc_fs_free_value(162ull << 30, false, &big), 0x7FFFFFFFu); CHECK(!big);
    }
    CHECK_EQ(mmc_fs_test_op(0x17, P, R), 0);              /* mount: native */

    mmc_fs_test_attach(NULL);
    snprintf(hp, sizeof hp, "%s/\xD0\xBF\xD0\xB0\xD0\xBF\xD0\xBA\xD0\xB0/f.txt", dir); CHECK_EQ(unlink(hp), 0);
    snprintf(hp, sizeof hp, "%s/\xD0\xBF\xD0\xB0\xD0\xBF\xD0\xBA\xD0\xB0", dir); CHECK_EQ(rmdir(hp), 0);
    snprintf(hp, sizeof hp, "%s/caf\xC3\xA9", dir); CHECK_EQ(rmdir(hp), 0);
    CHECK_EQ(rmdir(dir), 0);
}
