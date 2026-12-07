/* tests/test_t6b_baseband.c (named to run after test_core/test_mmu: it binds hle.tsv and maps the image) — M1-T6b: DSP / GPRSCU / AFC / TPU stubs and the empty SIM / SD slots.
 *   bb_dsp_proto   the E §2 handshake driven through bus_read/bus_write (ID, boot records up to BRANCH, pipe ACK)
 *   bb_regs        GPRSCU / AFC IDs, TPU counter (qbit) small and moving, TPU RAM ignored-but-stored
 *   bb_cards       SIM: TX completes (UARTOK -> VIC 24), no RX, T=0 header -> CHTIMEOUT; SD: CmdTimeOut -> VIC 148
 *   bb_dsp_image   (only with ../build/el71-native.bin) the firmware's own DSP bring-up code natively:
 *                  A04D6628("MODEM") + A0985288 (busy wait, mask ID lookup) + A0A76382 + A098569C + A09851A8
 *                  (the boot stream) + A0985180 (shared-RAM clear + DEC_INIT/MODU_INIT/RF_ADAPT) -> no SExit
 * Run: make test TESTS=bb_ */
#define _GNU_SOURCE
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "test.h"
#include "decode.h"
#include "dev.h"
#include "hle.h"
#include "irq.h"
#include "log.h"
#include "mem.h"
#include "timers.h"
#include "trap.h"
#include "cpu_regs.h"
#include "sysregs.h"
#include "baseband.h"

static uint32_t R(uint32_t a) { uint32_t v = 0xDEADBEEF; CHECK(bus_read(a, 4, &v)); return v; }
static uint32_t R16(uint32_t a) { uint32_t v = 0xDEADBEEF; CHECK(bus_read(a, 2, &v)); return v; }
static void W(uint32_t a, uint32_t v) { CHECK(bus_write(a, 4, v)); }
static void W16(uint32_t a, uint32_t v) { CHECK(bus_write(a, 2, v)); }

#define DSP PMB8876_DSP_BASE
#define SHM (DSP + DSP_RAM_BASE)
#define SIM PMB8876_SIM_BASE
#define MCI PMB8876_MCI_BASE

TEST(bb_dsp_proto)
{
    dev_reset_all();
    const dsp_stats_t *s = dsp_get_stats();
    CHECK_EQ(R(DSP + DSP_ID), 0xF022C031);
    W(DSP + DSP_CLC, 0x100);                                  /* A09852CA */
    CHECK_EQ(R(DSP + DSP_COM_STATUS) & 1, 0);                 /* A0A74508: not busy -> no SExit 6 */
    CHECK_EQ(R16(SHM), DSP_ROM_MASK_ID);                      /* A0985288: ROM mask 0801 -> stream A0C83C18 */
    /* boot stream: PLOAD(3 words), DLOAD(2), BRANCH */
    static const uint16_t recs[][5] = { { 0, 0x100, 3, 0x1111, 0x2222 }, { 1, 0x200, 2, 0x3333, 0x4444 },
                                        { 2, 0x0000, 0, 0, 0 } };
    for (unsigned i = 0; i < 3; i++) {
        for (unsigned j = 0; j < 5; j++) W16(SHM + 4 + 2 * j, recs[i][j]);
        W(DSP + DSP_COM_SET, 1);
        CHECK_EQ(R(DSP + DSP_COM_STATUS) & 1, 0);             /* A09851A8 spins on bit0 without a timeout */
        CHECK_EQ(s->booted, i == 2);
    }
    CHECK_EQ(s->boot_records, 3);
    CHECK_EQ(s->boot_words, 5);
    CHECK_EQ(s->boots, 1);
    /* A0985180: the ARM clears the shared RAM itself, then runtime commands on pipe 0 */
    for (uint32_t o = 0; o < 0xC00; o += 4) W(SHM + o, 0);
    CHECK_EQ(R16(SHM), 0);
    W16(SHM + 0x0A, 5);                                       /* DEC_INIT */
    W(DSP + DSP_COM_SET, 1);
    CHECK_EQ(R(DSP + DSP_COM_STATUS), 0);
    CHECK_EQ(R16(SHM + 0x0A), 0xFFFB);                        /* -5: accepted (A0A746E2 needs != 0) */
    W16(SHM + 0x0A, 67);                                      /* RF_ADAPT */
    W(DSP + DSP_COM_SET, 1);
    CHECK_EQ((int16_t)R16(SHM + 0x0A), -67);
    W16(SHM + 0x42, 45);                                      /* pipe 1: PCMPLAY */
    W16(SHM + 0x7A, 41);                                      /* pipe 2: MP3, rejected by mask 0801 */
    W(DSP + DSP_COM_SET, 6);
    CHECK_EQ((int16_t)R16(SHM + 0x42), -45);
    CHECK_EQ(R16(SHM + 0x7A), 0);
    CHECK_EQ(s->cmds[0], 2);
    CHECK_EQ(s->cmds[1], 1);
    CHECK_EQ(s->rejected, 1);
    /* byte and word access to the shared RAM, the write-only registers read 0 */
    W(SHM + 0x100, 0x44332211);
    CHECK_EQ(R16(SHM + 0x102), 0x4433);
    uint32_t b = 0;
    CHECK(bus_read(SHM + 0x101, 1, &b));
    CHECK_EQ(b, 0x22);
    CHECK_EQ(R(DSP + DSP_COM_SET), 0);
    CHECK_EQ(R(DSP + DSP_SEM_STATUS), 0);
    /* a DSP clock off/on cycle restarts the ROM: mask ID published again, next writes are boot records */
    W(DSP + DSP_CLC, MOD_CLC_DISR);
    W(DSP + DSP_CLC, 0x100);
    CHECK_EQ(R16(SHM), DSP_ROM_MASK_ID);
    CHECK(!s->booted);
    for (int l = 57; l <= 60; l++) CHECK_EQ(irq_level(l), 0);  /* the stub never interrupts the ARM */
    dev_reset_all();
}

TEST(bb_regs)
{
    dev_reset_all();
    CHECK_EQ(R(PMB8876_GPRSCU_BASE + GPRSCU_ID), 0xF003C022);
    CHECK_EQ(R(PMB8876_AFC_BASE + AFC_ID), 0xF004C011);
    W(PMB8876_AFC_BASE + AFC_AFCVAL, 0x1234);
    CHECK_EQ(R(PMB8876_AFC_BASE + AFC_AFCVAL), 0x1234);
    CHECK_EQ((R(PMB8876_GPRSCU_BASE + GPRSCU_STAT) & GPRSCU_STAT_INPUT_FREE) >> GPRSCU_STAT_INPUT_FREE_SHIFT, 32);
    W(PMB8876_GPRSCU_BASE + GPRSCU_CON, GPRSCU_CON_INIT);
    CHECK_EQ(R(PMB8876_GPRSCU_BASE + GPRSCU_CON) & GPRSCU_CON_INIT, 0);
    /* TPU: whichever model owns F6400000, the counter must stay well below the l1bbc limit 0x876 */
    const mmio_region_t *t = mmio_find(PMB8876_TPU_BASE);
    CHECK(t != NULL);
    printf("  TPU F6400000 owned by \"%s\"\n", t ? t->name : "?");
    uint32_t c0 = R(PMB8876_TPU_BASE + TPU_COUNTER), cmax = c0, changed = 0;
    for (int i = 0; i < 5000; i++) {
        uint32_t c = R(PMB8876_TPU_BASE + TPU_COUNTER);
        if (c != c0) changed++;
        if (c > cmax) cmax = c;
    }
    CHECK(cmax < 0x876);
    CHECK(changed > 0);
    CHECK(tpu_qbit() < 0x400);
    /* TPU RAM (RF event programs) is accepted and nothing happens */
    W(PMB8876_TPU_BASE + 0x1800, 0xCAFE0001);
    CHECK_EQ(R(PMB8876_TPU_BASE + 0x1800), 0xCAFE0001);
    CHECK(mmio_find(0xF6401FFC) != NULL);
}

static void wait_timers(uint64_t ns)
{
    uint64_t end = host_now_ns() + ns;
    while (host_now_ns() < end) { struct timespec ts = { 0, 200000 }; nanosleep(&ts, NULL); timers_run_due(); }
    timers_run_due();
}

TEST(bb_cards)
{
    dev_reset_all();
    /* ---- SIM ---- */
    CHECK_EQ(R(SIM + SIM_ID), 0xF000C032);
    CHECK(R(SIM + SIM_CLC) & MOD_CLC_DISS);                  /* reset: module disabled */
    W(SIM + SIM_CLC, 0x100);
    W(SIM + SIM_IRQEN, SIM_IRQEN_ENOKINT | SIM_IRQEN_ENCHTIMER);
    W(SIM + SIM_IMSC, SIM_IMSC_OK | SIM_IMSC_ERR);
    /* activation: VCC, clock, reset released -> no ATR ever */
    W(SIM + SIM_CON, SIM_CON_SIMEN | SIM_CON_UARTON | SIM_CON_SIMVCC | SIM_CON_SIMON | SIM_CON_SIMIOL);
    W(SIM + SIM_CON, SIM_CON_SIMEN | SIM_CON_UARTON | SIM_CON_SIMVCC | SIM_CON_SIMON | SIM_CON_SIMIOL | SIM_CON_SIMRST);
    wait_timers(30000000);
    CHECK_EQ(R(SIM + SIM_STAT) & SIM_STAT_SIMDET, 0);
    CHECK_EQ(R(SIM + SIM_RIS), 0);                            /* nothing received */
    CHECK_EQ(R(SIM + SIM_RXB), 0);
    CHECK_EQ(irq_level(PMB8876_SIM_OK_IRQ), 0);
    /* a transmitted byte completes after ~1 ms: UARTOK -> OK event -> VIC 24 */
    W(SIM + SIM_TXB, 0xA0);
    wait_timers(3000000);
    CHECK(R(SIM + SIM_STAT) & SIM_STAT_UARTOK);
    CHECK(R(SIM + SIM_RIS) & SIM_RIS_OK);
    CHECK_EQ(irq_level(PMB8876_SIM_OK_IRQ), 1);
    W(SIM + SIM_ICR, SIM_ICR_OK);
    CHECK_EQ(irq_level(PMB8876_SIM_OK_IRQ), 0);
    CHECK_EQ(R(SIM + SIM_STAT) & SIM_STAT_UARTOK, 0);
    /* hardware T=0: 5 header bytes, then the procedure byte never comes -> character timer -> ERR (VIC 22) */
    W(SIM + SIM_CHTIMER, 100);                               /* 100 ETU * 0x5D * 4 / 3.25 MHz ~ 11 ms */
    W(SIM + SIM_CON, R(SIM + SIM_CON) | SIM_CON_SIMT0);
    W(SIM + SIM_INS, 0xA4);
    for (int i = 0; i < 5; i++) {
        W(SIM + SIM_TXB, (uint32_t[]){ 0xA0, 0xA4, 0, 0, 2 }[i]);
        wait_timers(1500000);
        W(SIM + SIM_ICR, SIM_ICR_OK);
    }
    CHECK_EQ(irq_level(PMB8876_SIM_ERR_IRQ), 0);
    wait_timers(40000000);
    CHECK(R(SIM + SIM_STAT) & SIM_STAT_CHTIMEOUT);
    CHECK_EQ(irq_level(PMB8876_SIM_ERR_IRQ), 1);
    W(SIM + SIM_ICR, SIM_ICR_ERR);
    CHECK_EQ(irq_level(PMB8876_SIM_ERR_IRQ), 0);
    W(SIM + SIM_CON, 0);
    /* ---- SD ---- */
    CHECK_EQ(gpio_get_input(GPIO_PIN_MMC_CD), 0);            /* card detect: no card */
    CHECK_EQ(R(PMB8876_MMCI_BASE + MMCI_ID), 0xF041C022);
    CHECK_EQ(R(MCI + 0xFE0), 0x80);
    CHECK_EQ(R(MCI + 0xFFC), 0xB1);
    W(MCI + MCI_MASK0, MCI_STATUS_CMDTIMEOUT | MCI_STATUS_CMDSENT);
    W(MCI + MCI_POWER, 3);
    W(MCI + MCI_ARGUMENT, 0);
    W(MCI + MCI_COMMAND, MCI_COMMAND_ENABLE | 0);           /* CMD0, no response */
    CHECK(R(MCI + MCI_STATUS) & MCI_STATUS_CMDSENT);
    CHECK_EQ(irq_level(PMB8876_MCI_IRQ), 1);
    W(MCI + MCI_CLEAR, 0x7FF);
    CHECK_EQ(irq_level(PMB8876_MCI_IRQ), 0);
    W(MCI + MCI_ARGUMENT, 0x1AA);
    W(MCI + MCI_COMMAND, MCI_COMMAND_ENABLE | MCI_COMMAND_RESPONSE | 8);   /* CMD8 */
    CHECK_EQ(R(MCI + MCI_STATUS) & (MCI_STATUS_CMDTIMEOUT | MCI_STATUS_CMDRESPEND), MCI_STATUS_CMDTIMEOUT);
    CHECK_EQ(irq_level(PMB8876_MCI_IRQ), 1);
    W(MCI + MCI_CLEAR, 0x7FF);
    CHECK_EQ(irq_level(PMB8876_MCI_IRQ), 0);
    dev_reset_all();
}

/* ------------------------------------------------------------------ the firmware's own DSP bring-up */
static const char *image_path(void)
{
    static const char *c[] = { "../build/el71-native.bin", "build/el71-native.bin" };
    for (unsigned i = 0; i < ARRAY_SIZE(c); i++) if (access(c[i], R_OK) == 0) return c[i];
    return NULL;
}
static uint32_t gcall(uint32_t fn, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3)
{
    uint32_t a[4] = { a0, a1, a2, a3 };
    return hle_call_guest(fn, a, 4, 0x00082A4C);
}
static bool mapped_here;
static bool map_image(void)
{
    const char *img = image_path();
    if (!img) return false;
    if (!mem_flash_len) {
        mapped_here = true;
        int fd = open(img, O_RDONLY | O_CLOEXEC);
        struct stat stt;
        fstat(fd, &stt);
        uint32_t len = (stt.st_size > FLASH_SIZE ? FLASH_SIZE : (uint32_t)stt.st_size) & ~0xFFFu;
        CHECK(mmap((void *)FLASH_BASE, len, PROT_READ | PROT_EXEC, MAP_SHARED | MAP_FIXED, fd, 0) == (void *)FLASH_BASE);
        CHECK(mmap((void *)FLASH_ALIAS, len, PROT_READ, MAP_SHARED | MAP_FIXED, fd, 0) == (void *)FLASH_ALIAS);
        mem_note(FLASH_BASE, len, PROT_READ | PROT_EXEC, "flash");
        mem_note(FLASH_ALIAS, len, PROT_READ, "flash-b0");
        mem_flash_fd = fd;
        mem_flash_len = len;
        const char *sites = access("../build/patches.bin", R_OK) == 0 ? "../build/patches.bin" : "build/patches.bin";
        const char *tsv = access("../patches/hle.tsv", R_OK) == 0 ? "../patches/hle.tsv" : "patches/hle.tsv";
        int lv = log_level;
        log_level = LOG_ERR;
        trap_load_sites(sites);
        hle_load_tsv(tsv);
        log_level = lv;
    }
    return true;
}

/* STM F4B00000 belongs to M1-T5; while it is absent the test maps a free-running stand-in (TIM0 +0x10), since
 * the firmware's busy-delay 8A054 spins on it */
static uint64_t stm_t0;
static uint32_t stm_rd(void *o, uint32_t off, unsigned size)
{
    static uint32_t bump;
    return off == 0x10 ? (uint32_t)((host_now_ns() - stm_t0) * 26 / 1000) + bump++ : 0;
}
static void stm_wr(void *o, uint32_t off, uint32_t val, unsigned size) {}
static const mmio_ops_t stm_ops = { stm_rd, stm_wr };

#define STATE 0xA8EA30B0u     /* DSP driver state (A0985538) */
#define MODEM_H 0xA8EF4A18u   /* resource handle "MODEM" (A0985540) */

TEST(bb_dsp_image)
{
    if (!map_image()) { printf("  (skip: no build/el71-native.bin)\n"); return; }
    dev_reset_all();
    bool own_stm = !mmio_find(0xF4B00010);
    if (own_stm) { stm_t0 = host_now_ns(); mmio_map(0xF4B00000, 0x100, &stm_ops, NULL, "test-stm"); }
    /* SRAM code 8A000 (STM tick readers 8A038/8A044 used by the DSP time-outs), as the reset code copies it */
    memcpy((void *)0x8A000, (void *)0xA12DFE64, 0x13C8);
    __builtin___clear_cache((char *)0x8A000, (char *)0x8A000 + 0x13C8);
    test_arm_fatal();
    /* resource client, as A09852CA step 1 */
    strcpy((char *)0xA8FFF000, "MODEM");
    uint32_t h = gcall(0xA04D6628, 0x10001, 0xA8FFF000, 0, 0);
    printf("  A04D6628(0x10001, \"MODEM\") -> %08x  fatal=%d %s\n", h, test_fatal_count, test_fatal_what);
    CHECK_EQ(test_fatal_count, 0);
    CHECK(h != 0xFFFFFFFFu);
    *(volatile uint32_t *)MODEM_H = h;
    W(DSP + DSP_CLC, 0x100);                                  /* A09852CA: F6000000 = 0x100 */
    /* informational: EELITE block 0x41 (version 6, 0x18 bytes, else SExit 0xB/0xC/0xD) through the firmware's
     * reader; needs the EEPROM/FFS state of a booted phone (M1-T7), so only printed here */
    *(volatile uint32_t *)0xA8FFF010 = 0xFFFFFFFF;
    *(volatile uint32_t *)0xA8FFF014 = 0xFFFFFFFF;
    uint32_t erc = gcall(0xA04EE8E0, 0x41, 0xA8FFF010, 0xA8FFF014, 0);
    printf("  GetEELiteBlockSizeVersion(0x41) -> %d, size %#x, version %u (want 0, 0x18, 6)  fatal=%d %s\n", (int)erc,
           *(volatile uint32_t *)0xA8FFF010, *(volatile uint32_t *)0xA8FFF014 & 0xFF, test_fatal_count, test_fatal_what);
    test_arm_fatal();
    /* EELITE block 0x41 needs the FFS (M1-T7); its SExits 0xB/0xC/0xD are not reachable from here */
    gcall(0xA0985289, 0, 0, 0, 0);                            /* busy wait (SExit 6), mask ID lookup (SExit 0xE) */
    printf("  A0985288: fatal=%d %s  state: id %04x idx %u\n", test_fatal_count, test_fatal_what,
           *(volatile uint16_t *)(STATE + 2), *(volatile uint8_t *)(STATE + 1));
    CHECK_EQ(test_fatal_count, 0);
    CHECK_EQ(*(volatile uint16_t *)(STATE + 2), DSP_ROM_MASK_ID);
    CHECK_EQ(*(volatile uint8_t *)(STATE + 1), 1);
    gcall(0xA0A76383, 2, 0, 0, 0);
    CHECK_EQ(test_fatal_count, 0);
    uint32_t stream = gcall(0xA098569D, 0, 0, 0, 0);          /* stream for mask 0801 */
    CHECK_EQ(stream, 0xA0C83C18);
    CHECK_EQ(test_fatal_count, 0);
    gcall(0xA09851A9, stream, 0, 0, 0);                       /* the boot stream (spins on F6000024 bit0) */
    const dsp_stats_t *s = dsp_get_stats();
    printf("  A09851A8: fatal=%d %s  records %u (PLOAD %u DLOAD %u BRANCH %u), words %u\n", test_fatal_count,
           test_fatal_what, s->boot_records, s->boot_types[0], s->boot_types[1], s->boot_types[2], s->boot_words);
    CHECK_EQ(test_fatal_count, 0);
    CHECK(s->booted);
    /* E §8 estimated "about 16 records, 7261 words": the stream A0C83C18 has 37 records (28 PLOAD, 8 DLOAD, BRANCH) */
    CHECK_EQ(s->boot_records, 37);
    CHECK_EQ(s->boot_words, 7261);
    CHECK_EQ(s->boot_types[2], 1);
    gcall(0xA0985181, 0, 0, 0, 0);                            /* clear shared RAM, DEC_INIT x n, MODU_INIT, RF_ADAPT */
    printf("  A0985180: fatal=%d %s  commands pipe0 %u (last %d), rejected %u\n", test_fatal_count, test_fatal_what,
           s->cmds[0], (int16_t)s->last_cmd[0], s->rejected);
    CHECK_EQ(test_fatal_count, 0);
    CHECK(s->cmds[0] >= 3);
    CHECK_EQ(s->rejected, 0);
    CHECK_EQ((int16_t)s->last_cmd[0], 67);                    /* RF_ADAPT is the last one */
    if (own_stm) mmio_unmap(0xF4B00000);
    if (mapped_here) {          /* later tests (test_core ITCM copies) map their own things inside A0000000.. */
        munmap((void *)FLASH_BASE, mem_flash_len);
        munmap((void *)FLASH_ALIAS, mem_flash_len);
        mem_note(FLASH_BASE, 0, PROT_NONE, "flash");
        mem_note(FLASH_ALIAS, 0, PROT_NONE, "flash-b0");
        close(mem_flash_fd);
        mem_flash_fd = -1;
        mem_flash_len = 0;
        mapped_here = false;
    }
    dev_reset_all();
}
