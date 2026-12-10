/* tests/test_flash.c — CFI flash model (dev/flash.c, M1-T7) on a scratch 16 MB file mapped at test windows.
 *  flash_query     ID / CFI "QRY" / OTP (ESN+IMEI encoding) / partition goes PROT_NONE and back
 *  flash_program   lock/unlock, erase, word program (AND semantics), buffered program, status bits, file contents
 *  flash_guest     the same through real guest stores/loads (SIGSEGV -> decoder -> model), incl. A-window reads
 *  flash_exec_win  executing from a partition in command mode opens the page (warning) and still runs
 *  flash_workcopy  working copy: created from the base, written blocks survive a rebuild after the base changed */
#define _GNU_SOURCE
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "test.h"
#include "flash.h"
#include "decode.h"
#include "mem.h"
#include "hle.h"
#include "log.h"
#include "mmu.h"

#define TA 0x50000000u
#define TB 0x58000000u
#define TLEN 0x01000000u
#define FBLOB 0xA8003000u
#define FSTACK 0xA8104000u
#define TFILE "build/test-flash.bin"
#define WA 0x60000000u
#define WB 0x68000000u

extern char fb_start[], fb_end[], fb_strh[], fb_ldrh[], fb_cmd_read[], fb_ldr[];
static int tfd = -1;

static uint32_t gcall(const char *sym, uint32_t a0, uint32_t a1, uint32_t a2)
{
    static bool loaded;
    if (!loaded) { guest_load_blob(FBLOB, fb_start, fb_end); loaded = true; }
    uint32_t a[3] = { a0, a1, a2 };
    return hle_call_guest(FBLOB + (uint32_t)(sym - fb_start), a, 3, FSTACK);
}

static bool setup(void)
{
    if (tfd >= 0) return true;
    tfd = open(TFILE, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (tfd < 0 || ftruncate(tfd, TLEN)) { printf("  (skip: cannot create %s)\n", TFILE); return false; }
    static const uint32_t code[] = { 0xE3A00007, 0xE12FFF1E };   /* mov r0,#7; bx lr */
    if (pwrite(tfd, code, sizeof code, 0x100000) != sizeof code) return false;
    void *a = mmap((void *)TA, TLEN, PROT_READ | PROT_EXEC, MAP_SHARED | MAP_FIXED_NOREPLACE, tfd, 0);
    void *b = mmap((void *)TB, TLEN, PROT_READ, MAP_SHARED | MAP_FIXED_NOREPLACE, tfd, 0);
    if (a != (void *)TA || b != (void *)TB) { printf("  (skip: test windows not free)\n"); return false; }
    CHECK_EQ(flash_attach(TA, TB, TLEN, tfd), 0);
    unlink(TFILE);                                       /* stays alive while mapped */
    return true;
}

static uint32_t rd16(uint32_t a) { uint32_t v = 0; bus_read(a, 2, &v); return v; }
static void wr16(uint32_t a, uint32_t v) { bus_write(a, 2, v); }

TEST(flash_query)
{
    if (!setup()) return;
    flash_set_otp("182A8C32", "123456789012345");
    CHECK(mem_readable(TA, 4));
    wr16(TB + 0xAAA, 0x98);
    CHECK(!flash_bank_in_array(0));
    CHECK(!mem_readable(TA, 4));
    CHECK(!mem_readable(TB + 0x10000, 4));
    CHECK(mem_readable(TA + 0x800000, 4));               /* other partition unaffected */
    CHECK_EQ(rd16(TB + 0x20), 'Q');
    CHECK_EQ(rd16(TB + 0x22), 'R');
    CHECK_EQ(rd16(TB + 0x24), 'Y');
    CHECK_EQ(rd16(TB + 0x21A), '1');                     /* PRI table at query index 0x10A: [0x10D] = '1' */
    CHECK_EQ(rd16(TB + 2 * 0x10A), 'P');
    wr16(TB, 0xFF);
    CHECK(flash_bank_in_array(0));
    CHECK(mem_readable(TA, 4));
    wr16(TB + 0x800000, 0x90);                           /* partition 1: ID */
    CHECK_EQ(rd16(TB + 0x800000), 0x0020);
    CHECK_EQ(rd16(TB + 0x800002), 0x8819);
    CHECK_EQ(rd16(TB + 0x800004), 0x11);                 /* lock status: block locked + EFA block locked (power-on) */
    CHECK_EQ(rd16(TB + 0x80000A), 0xF907);
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x80), 0x0002);    /* OTP0 lock word */
    /* esnToOtp("182A8C32"): bytes 32^32, 8C^E5, 2A^F7, 18^03 -> 00 69 DD 1B */
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x81), 0x6900);
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x82), 0x1BDD);
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x83), 0x0000);
    /* imeiToOtp("123456789012345"): "0000" "214365870921430"... -> bytes 00 00 21 43 65 87 09 21 43 FF */
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x89), 0x0000);
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x8A), 0x4321);
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x8D), 0xFF43);
    CHECK_EQ(rd16(TB + 0x800000 + 2 * 0x8E), 0xFFFF);
    uint32_t w = 0;
    bus_read(TB + 0x800000, 4, &w);                      /* 32-bit read in query mode = two halfwords */
    CHECK_EQ(w, 0x88190020);
    wr16(TB + 0x800000, 0xFF);
    CHECK(mem_readable(TA + 0x800000, 4));
    /* MMU on: A0 = cached view, only the uncached alias follows the chip */
    uint32_t sctlr = cp15.sctlr;
    cp15.sctlr |= SCTLR_M;
    wr16(TB + 0x800000, 0x90);
    CHECK(mem_readable(TA + 0x800000, 4));
    CHECK(!mem_readable(TB + 0x800000, 4));
    CHECK_EQ(rd16(TB + 0x800002), 0x8819);
    CHECK_EQ(rd16(TA + 0x800002), *(volatile uint16_t *)(uintptr_t)(TA + 0x800002));   /* array data */
    wr16(TB + 0x800000, 0xFF);
    CHECK(flash_bank_in_array(1));
    CHECK(!mem_readable(TB + 0x800000, 4));              /* lazy: B0 stays PROT_NONE until the next B0 read */
    flash_stats_t l0, l1;
    flash_get_stats(&l0);
    uint16_t arr = *(volatile uint16_t *)(uintptr_t)(TA + 0x800002);
    test_arm_fatal();
    CHECK_EQ(gcall(fb_ldrh, TB + 0x800002, 0, 0), arr);  /* that read traps, returns array data, opens the page */
    CHECK_EQ(*(volatile uint16_t *)(uintptr_t)(TB + 0x800002), arr);               /* page readable now */
    CHECK_EQ(gcall(fb_ldrh, TB + 0x800002, 0, 0), arr);
    flash_get_stats(&l1);
    CHECK_EQ(l1.lazy_pages - l0.lazy_pages, 1);          /* second read did not trap again */
    wr16(TB + 0x800000, 0x70);                           /* command: opened page closed again */
    CHECK_EQ(gcall(fb_ldrh, TB + 0x800002, 0, 0), 0x80); /* guest load of that page = status, i.e. it trapped */
    CHECK_EQ(gcall(fb_ldrh, TB + 0x8FF000, 0, 0), 0x80);
    wr16(TB + 0x800000, 0xFF);
    CHECK(!mem_readable(TB + 0x800000, 4));
    CHECK_EQ(test_fatal_count, 0);
    flash_settle();
    CHECK(mem_readable(TB + 0x800000, 4));
    cp15.sctlr = sctlr;
}

TEST(flash_program)
{
    if (!setup()) return;
    const uint32_t blk = 0x40000;                        /* block 1 of partition 0 */
    flash_stats_t s0, s1;
    flash_get_stats(&s0);
    wr16(TB + blk, 0x40);                                /* program while locked -> status bit 1 */
    wr16(TB + blk + 0x10, 0x1234);
    CHECK_EQ(rd16(TB + blk) & 0x82, 0x82);
    wr16(TB + blk, 0x50);                                /* clear status */
    CHECK_EQ(rd16(TB + blk), 0x80);
    wr16(TB + blk, 0x60);
    wr16(TB + blk, 0xD0);                                /* unlock */
    wr16(TB + blk, 0x20);
    wr16(TB + blk + 0x1234, 0xD0);                       /* erase block */
    CHECK_EQ(rd16(TB + blk), 0x80);
    wr16(TB + blk, 0xFF);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TA + blk), 0xFFFFFFFF);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TA + blk + 0x3FFFC), 0xFFFFFFFF);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TA + blk + 0x40000), 0);     /* next block untouched */
    wr16(TB + blk + 0x10, 0x40);
    wr16(TB + blk + 0x10, 0x1234);
    CHECK_EQ(rd16(TB + blk), 0x80);
    wr16(TB + blk, 0xFF);
    CHECK_EQ(*(volatile uint16_t *)(uintptr_t)(TA + blk + 0x10), 0x1234);
    wr16(TB + blk + 0x10, 0x41);
    wr16(TB + blk + 0x10, 0xFFF0);                       /* program can only clear bits */
    wr16(TB + blk, 0xFF);
    CHECK_EQ(*(volatile uint16_t *)(uintptr_t)(TA + blk + 0x10), 0x1230);
    /* buffered program: E8, count-1, words, D0 */
    wr16(TB + blk + 0x100, 0xE8);
    CHECK_EQ(rd16(TB + blk + 0x100) & 0x80, 0x80);
    wr16(TB + blk + 0x100, 3);
    for (unsigned i = 0; i < 4; i++) wr16(TB + blk + 0x100 + 2 * i, 0xA000 + i);
    wr16(TB + blk + 0x100, 0xD0);
    CHECK_EQ(rd16(TB + blk + 0x100), 0x80);
    wr16(TB + blk, 0xFF);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TA + blk + 0x100), 0xA001A000);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TB + blk + 0x104), 0xA003A002);
    uint16_t f = 0;
    CHECK_EQ(pread(tfd, &f, 2, blk + 0x106), 2);                   /* it is in the file (= survives a restart) */
    CHECK_EQ(f, 0xA003);
    /* buffered program out of order, with a rewrite of an address already in the buffer (last value wins) */
    wr16(TB + blk + 0x200, 0xE9);
    wr16(TB + blk + 0x200, 3);
    wr16(TB + blk + 0x206, 0x1111);
    wr16(TB + blk + 0x200, 0x2222);
    wr16(TB + blk + 0x206, 0x3333);
    wr16(TB + blk + 0x202, 0x4444);
    bus_write(TB + blk + 0x204, 2, 0x5555);
    wr16(TB + blk + 0x200, 0xD0);
    CHECK_EQ(rd16(TB + blk + 0x200), 0x80);
    wr16(TB + blk, 0xFF);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TA + blk + 0x200), 0x44442222);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TA + blk + 0x204), 0x33335555);
    CHECK_EQ(*(volatile uint32_t *)(uintptr_t)(TA + blk + 0x208), 0xFFFFFFFF);
    /* buffered program crossing the block -> sequence error */
    wr16(TB + blk + 0x3FFFE, 0xE8);
    wr16(TB + blk + 0x3FFFE, 1);
    wr16(TB + blk + 0x3FFFE, 0x1111);
    wr16(TB + blk + 0x40000, 0x2222);
    CHECK_EQ(rd16(TB + blk) & 0x30, 0x30);
    wr16(TB + blk, 0x50);
    wr16(TB + blk, 0xFF);
    CHECK(flash_bank_in_array(0));
    /* 0xAA/0x55 AMD probe = back to read array */
    wr16(TB + 0xAAA, 0xAA);
    CHECK(flash_bank_in_array(0));
    flash_get_stats(&s1);
    CHECK_EQ(s1.erases - s0.erases, 1);
    CHECK_EQ(s1.buffered - s0.buffered, 2);
    CHECK(flash_dirty_map()[0] & 2);                     /* block 1 marked written */
}

TEST(flash_guest)
{
    if (!setup()) return;
    test_arm_fatal();
    CHECK_EQ(gcall(fb_cmd_read, TB + 0x800000, 0x90, TB + 0x800002), 0x8819);   /* strh+ldrh through SIGSEGV */
    CHECK_EQ(gcall(fb_ldrh, TA + 0x800000, 0, 0), 0x0020);                        /* cached window reads ID too */
    CHECK_EQ(gcall(fb_ldr, TA + 0x800000, 0, 0), 0x88190020);
    gcall(fb_strh, TA + 0x800000, 0xFF, 0);                                      /* write via A window */
    CHECK(flash_bank_in_array(1));
    CHECK_EQ(gcall(fb_ldrh, TA + 0x800000, 0, 0), 0);                             /* file data (zeros) */
    CHECK_EQ(gcall(fb_cmd_read, TB + 0x40000, 0x70, TB + 0x40000), 0x80);
    gcall(fb_strh, TB + 0x40000, 0xFF, 0);
    CHECK_EQ(gcall(fb_ldrh, TA + 0x40010, 0, 0), *(volatile uint16_t *)(uintptr_t)(TB + 0x40010));
    CHECK_EQ(test_fatal_count, 0);
}

TEST(flash_exec_win)
{
    if (!setup()) return;
    test_arm_fatal();
    flash_stats_t s0, s1;
    flash_get_stats(&s0);
    wr16(TB, 0x70);
    CHECK(!mem_readable(TA + 0x100000, 4));
    CHECK_EQ(hle_call_guest(TA + 0x100000, NULL, 0, FSTACK), 7);
    flash_get_stats(&s1);
    CHECK_EQ(s1.exec_windows - s0.exec_windows, 1);
    CHECK_EQ(rd16(TB), 0x80);                            /* still in status mode */
    wr16(TB, 0xFF);
    CHECK(mem_readable(TA + 0x100000, 4));
    CHECK_EQ(test_fatal_count, 0);
}

static void put(const char *p, uint32_t off, uint32_t v) { int fd = open(p, O_WRONLY); CHECK_EQ(pwrite(fd, &v, 4, off), 4); close(fd); }
static uint32_t get(const char *p, uint32_t off) { uint32_t v = 0; int fd = open(p, O_RDONLY); if (pread(fd, &v, 4, off) != 4) v = 0xBAD0BAD0; close(fd); return v; }

TEST(flash_workcopy)
{
    if (!setup()) return;
    flash_detach();                                      /* model is a singleton: use other windows, re-attach after */
    const char *base = "build/test-flash-base.bin";
    int fd = open(base, O_RDWR | O_CREAT | O_TRUNC, 0644);
    CHECK(fd >= 0 && ftruncate(fd, 0x200000) == 0);     /* 8 blocks */
    close(fd);
    put(base, 0x00010, 0x11111111);
    put(base, 0x40010, 0x22222222);
    unlink("build/test-flash-base.bin.work");
    unlink("build/test-flash-base.bin.work.meta");
    int lv = log_level;
    log_level = LOG_WARN;
    flash_opt_reset = 0;
    const char *w = flash_prepare_image(base);
    CHECK(w && !strcmp(w, "build/test-flash-base.bin.work"));
    CHECK_EQ(get(w, 0x40010), 0x22222222);
    /* the firmware erases + programs block 1 of the working copy */
    int wfd = open(w, O_RDWR);
    CHECK(mmap((void *)WA, 0x200000, PROT_READ | PROT_EXEC, MAP_SHARED | MAP_FIXED, wfd, 0) == (void *)WA);
    CHECK(mmap((void *)WB, 0x200000, PROT_READ, MAP_SHARED | MAP_FIXED, wfd, 0) == (void *)WB);
    CHECK_EQ(flash_attach(WA, WB, 0x200000, wfd), 0);
    wr16(WB + 0x40000, 0x60); wr16(WB + 0x40000, 0xD0);
    wr16(WB + 0x40000, 0x20); wr16(WB + 0x40000, 0xD0);
    wr16(WB + 0x40020, 0x40); wr16(WB + 0x40020, 0xBEEF);
    wr16(WB, 0xFF);
    CHECK_EQ(get(w, 0x40020), 0xFFFFBEEF);
    flash_detach();
    close(wfd);
    /* restart with the same base: file kept */
    w = flash_prepare_image(base);
    CHECK_EQ(get(w, 0x40020), 0xFFFFBEEF);
    /* base image rebuilt (code changed in block 0, mtime changes) -> rebuilt, block 1 carried over */
    usleep(20000);
    put(base, 0x00010, 0x33333333);
    w = flash_prepare_image(base);
    CHECK_EQ(get(w, 0x00010), 0x33333333);
    CHECK_EQ(get(w, 0x40020), 0xFFFFBEEF);
    CHECK_EQ(get(w, 0x40010), 0xFFFFFFFF);
    /* --flash-reset */
    flash_opt_reset = 1;
    w = flash_prepare_image(base);
    flash_opt_reset = 0;
    CHECK_EQ(get(w, 0x40020), 0);
    CHECK_EQ(get(w, 0x40010), 0x22222222);
    log_level = lv;
    flash_workcopy_close();
    munmap((void *)WA, 0x200000);
    munmap((void *)WB, 0x200000);
    unlink(base);
    unlink("build/test-flash-base.bin.work");
    unlink("build/test-flash-base.bin.work.meta");
    CHECK_EQ(flash_attach(TA, TB, TLEN, tfd), 0);
}
