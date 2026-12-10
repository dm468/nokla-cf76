/* tests/test_mmc.c — memory card (dev/mmc.c): formatter, SD identification as the EL71 driver does it, block read and
 * write through the FIFO, card removed again at the end (the other tests expect an empty slot). */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include "test.h"
#include "decode.h"
#include "dev.h"
#include "irq.h"
#include "timers.h"
#include "cpu_regs.h"
#include "mmc.h"

#define MCI PMB8876_MCI_BASE
static uint32_t R(uint32_t a) { uint32_t v = 0xDEADBEEF; CHECK(bus_read(a, 4, &v)); return v; }
static void W(uint32_t a, uint32_t v) { CHECK(bus_write(a, 4, v)); }

/* one command, waits for the completion timer; returns STATUS */
static uint32_t cmd(unsigned idx, uint32_t arg, uint32_t flags)
{
    W(MCI + MCI_CLEAR, 0x7FF);
    W(MCI + MCI_ARGUMENT, arg);
    W(MCI + MCI_COMMAND, MCI_COMMAND_ENABLE | flags | idx);
    uint64_t t0 = host_now_ns();
    while ((R(MCI + MCI_STATUS) & MCI_STATUS_CMDACTIVE) && host_now_ns() - t0 < 100000000ull) timers_run_due();
    return R(MCI + MCI_STATUS);
}
#define SHORT MCI_COMMAND_RESPONSE
#define LONG (MCI_COMMAND_RESPONSE | MCI_COMMAND_LONGRSP)

TEST(mmc_card)
{
    char path[] = "/tmp/el71test-mmcXXXXXX";
    int fd = mkstemp(path);
    CHECK(fd >= 0);
    close(fd);
    CHECK(mmc_format(path, 32, 0) < 0);            /* exists: refused */
    CHECK(mmc_format("/dev/null", 32, 1) < 0);     /* not a regular file (a raw card): never truncated/unlinked */
    CHECK(mmc_attach("/dev/null") < 0);            /* char device: size 0 -> too small, slot stays empty */
    CHECK(!mmc_card_present());
    CHECK_EQ(mmc_format(path, 32, 1), 0);
    CHECK_EQ(mmc_attach(path), 0);
    CHECK(mmc_card_present());

    W(MCI + MCI_POWER, 3);
    CHECK(cmd(0, 0, 0) & MCI_STATUS_CMDSENT);
    CHECK(cmd(8, 0x1AA, SHORT) & MCI_STATUS_CMDRESPEND);
    CHECK_EQ(R(MCI + MCI_RESPONSE0), 0x1AA);
    CHECK(cmd(1, 0, SHORT) & MCI_STATUS_CMDTIMEOUT);   /* MMC init: an SD card does not answer */
    CHECK(cmd(55, 0, SHORT) & MCI_STATUS_CMDRESPEND);
    CHECK(R(MCI + MCI_RESPONSE0) & (1u << 5));          /* APP_CMD */
    CHECK(cmd(41, 0x00FF8000, SHORT) & MCI_STATUS_CMDRESPEND);
    CHECK(R(MCI + MCI_RESPONSE0) & 0x80000000u);
    CHECK(cmd(2, 0, LONG) & MCI_STATUS_CMDRESPEND);
    CHECK_EQ(R(MCI + MCI_RESPONSE0) >> 24, 0x1D);
    CHECK(cmd(3, 0, SHORT) & MCI_STATUS_CMDRESPEND);
    uint32_t rca = R(MCI + MCI_RESPONSE0) & 0xFFFF0000u;
    CHECK_EQ(R(MCI + MCI_RESPONSE0) & 0x1E00, 2 << 9);  /* ident */
    CHECK(cmd(9, rca, LONG) & MCI_STATUS_CMDRESPEND);
    uint32_t c0 = R(MCI + MCI_RESPONSE0), c1 = R(MCI + MCI_RESPONSE1), c2 = R(MCI + MCI_RESPONSE2);
    /* CSD v1: READ_BL_LEN, C_SIZE, C_SIZE_MULT -> 32 MB */
    unsigned bl = (c1 >> 16) & 0xF, csize = ((c1 & 0x3FF) << 2) | (c2 >> 30), mult = (c2 >> 15) & 7;
    CHECK_EQ(c0 >> 30, 0);
    CHECK_EQ((uint64_t)(csize + 1) << (mult + 2) << bl, 32ull << 20);
    CHECK(cmd(7, rca, SHORT) & MCI_STATUS_CMDRESPEND);
    CHECK(cmd(16, 512, SHORT) & MCI_STATUS_CMDRESPEND);
    CHECK_EQ(R(MCI + MCI_RESPONSE0) & 0x1E00, 4 << 9);  /* tran */

    /* read the MBR through the FIFO (DATACTRL before the command, as the firmware) */
    W(MCI + MCI_DATALENGTH, 512);
    W(MCI + MCI_DATACTRL, 0x93);
    CHECK(cmd(17, 0, SHORT) & MCI_STATUS_CMDRESPEND);
    uint32_t mbr[128];
    for (int i = 0; i < 128; i++) mbr[i] = R(MCI + MCI_FIFO0);
    CHECK_EQ(mbr[127] >> 16, 0xAA55);
    CHECK_EQ(mbr[(446 + 8) / 4] >> 16 | (mbr[(446 + 8) / 4 + 1] & 0xFFFF) << 16, 2048);   /* partition start */
    CHECK(R(MCI + MCI_STATUS) & MCI_STATUS_DATAEND);

    /* write block 100, read it back */
    W(MCI + MCI_DATALENGTH, 512);
    W(MCI + MCI_DATACTRL, 0x90);
    CHECK(cmd(24, 100 * 512, SHORT) & MCI_STATUS_CMDRESPEND);
    W(MCI + MCI_DATACTRL, 0x91);
    for (int i = 0; i < 128; i++) W(MCI + MCI_FIFO0, 0xC0DE0000u + i);
    CHECK(R(MCI + MCI_STATUS) & MCI_STATUS_DATAEND);
    CHECK_EQ(cmd(13, rca, SHORT) & MCI_STATUS_CMDRESPEND, MCI_STATUS_CMDRESPEND);
    CHECK_EQ(R(MCI + MCI_RESPONSE0) & 0x1E00, 4 << 9);
    mmc_attach(NULL);                                   /* flushes, closes */
    fd = open(path, O_RDONLY);
    uint32_t w = 0;
    CHECK_EQ(pread(fd, &w, 4, 100 * 512 + 4 * 77), 4);
    CHECK_EQ(w, 0xC0DE0000u + 77);
    close(fd);
    unlink(path);
    CHECK(!mmc_card_present());
    CHECK(cmd(0, 0, 0) & MCI_STATUS_CMDSENT);
    CHECK(cmd(8, 0x1AA, SHORT) & MCI_STATUS_CMDTIMEOUT);
    W(MCI + MCI_CLEAR, 0x7FF);
    W(MCI + MCI_MASK0, 0);
    W(MCI + MCI_POWER, 0);
}
