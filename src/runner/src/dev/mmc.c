/* dev/mmc.c — memory card slot of the EL71 (drive 4:\): MMCI F7300000 wrapper + MCI PL180 F7301000 + an SD card
 * backed by one raw image file (mmc.h).  Register behaviour follows the pmb887x-emu-web model qemu/hw/arm/pmb887x/mci.c
 * (verified with EL71v45, doc/sd-card.md), the card side follows qemu hw/sd/sd.c (SD v2: standard capacity up to 2 GB,
 * high capacity (SDHC: CCS, CSD v2.0, block addresses) above, up to 32 GB; the firmware needs the SDHC patch).
 *
 *  - Commands complete MCI_CMD_DELAY_NS after the COMMAND write (host timer), so the ISR sees CmdRespEnd/CmdSent.
 *    Long responses use the PL180 word order (RESP0 = bits 127..96).  Without a card every command with a response
 *    times out at once and one without completes at once (the old dev/cards.c behaviour, kept for the tests).
 *  - Reads: DATACTRL (enable, read) is written before CMD17/18; the data path starts after the response, if the
 *    command succeeded.  Writes: DATACTRL is enabled after the response; the data path starts on that write.
 *  - Data moves by DMA (DMAC peripheral flow control: rx_avail/tx_want = words left in the transfer) or through the
 *    FIFO window +0x80..+0xBC.  A transfer (<= 64 KB) is staged in one buffer: read with one pread when it starts,
 *    written with one pwrite when its last word is in.  DataEnd/DataBlockEnd are set when the last word moved.
 *  - Request lines 6 and 13, select 1 (SCU_DMARS; line 6 select 0 is USART1 TX).
 * Thread F only. */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <linux/fs.h>
#include <time.h>
#include <unistd.h>
#include "dev.h"
#include "decode.h"
#include "irq.h"
#include "lcd.h"
#include "log.h"
#include "mmc.h"
#include "mmc_fs.h"
#include "pmb_mod.h"
#include "timers.h"

const char *mmc_opt_path;
static bool mlog;           /* EL71_MMC_LOG=1: every command and transfer at info level */
#define MLOG(...) do { if (mlog) LOGI("mmc", __VA_ARGS__); else LOGT("mmc", __VA_ARGS__); } while (0)

#define MCI_CMD_DELAY_NS   5000ull
#define MCI_FLUSH_NS       2000000000ull
#define MCI_FIFO_LO        0x80u
#define MCI_FIFO_HI        0xC0u
#define MCI_ST_STATIC_MASK 0x7FFu
#define MCI_DMA_LINE_A     6
#define MCI_DMA_LINE_B     13

/* card status bits (R1) */
#define CS_OUT_OF_RANGE    (1u << 31)
#define CS_ADDRESS_ERROR   (1u << 30)
#define CS_BLOCK_LEN_ERROR (1u << 29)
#define CS_ILLEGAL_COMMAND (1u << 22)
#define CS_ERROR           (1u << 19)
#define CS_READY_FOR_DATA  (1u << 8)
#define CS_APP_CMD         (1u << 5)
#define CS_STATE_SHIFT     9
/* OCR (R3) */
#define OCR_BUSY_DONE      (1u << 31)
#define OCR_CCS            (1u << 30)   /* card capacity status: SDHC */
#define OCR_HCS            (1u << 30)   /* ACMD41 argument: host supports SDHC */

enum { ST_IDLE, ST_READY, ST_IDENT, ST_STBY, ST_TRAN, ST_DATA, ST_RCV, ST_PRG, ST_DIS };
enum { D_NONE, D_READ, D_WRITE };
enum { R_NONE, R_SHORT, R_LONG };

static mmc_stats_t st;
const mmc_stats_t *mmc_get_stats(void) { return &st; }

/* ---------------------------------------------------------------- the card */
static struct {
    int fd;
    const char *path;
    uint64_t size;             /* image size (capacity reported in the CSD may round down; SDHC: <= 32 GB) */
    bool hc;                   /* SDHC (size > 2 GB): CCS in the OCR, CSD v2.0, data commands take block numbers */
    uint8_t cid[16], csd[16], scr[8], ssr[64];
    int state;
    bool acmd, powered;
    uint16_t rca;
    uint32_t blklen, errs;     /* errs: sticky status bits for the next R1 */
    /* data the card has queued for the controller */
    int dmode;                 /* D_READ / D_WRITE */
    bool dmulti, dsmall;       /* multi-block (until CMD12); small = register data (SCR, SD status) */
    uint64_t daddr;            /* byte address of the next transfer */
    const uint8_t *dsrc;
    uint32_t dsrc_len;
    unsigned dcmd;
    bool dirty;
    bool suspended;            /* closed for a moment (mmc_suspend) */
    bool blk;                  /* raw block device (the Nokia's microSD, el71.sh card source sd): O_DIRECT|O_EXCL */
    bool fsmode;               /* 4:\ = Linux files (mmc_fs.c): fd is read-only, only for the size; no block I/O */
    htimer_t *flush_timer;
} card = { .fd = -1 };

bool mmc_card_present(void) { return card.fd >= 0; }
bool mmc_fs_mode(void) { return card.fsmode && card.fd >= 0; }
int mmc_card_kind(void) { return card.fd < 0 && !card.suspended ? 0 : card.blk ? 2 : 1; }

static void card_flush(void *o);
/* the overlay writes files straight onto the card (raw device or image) (rsvc_ovl.c card_write, on thread F: the firmware does not run
 * meanwhile): the device is flushed and closed so the kernel can mount it, then opened again.  The card's own state
 * (selected, RCA) stays as it was, the firmware never sees a change. */
int mmc_suspend(char *path, unsigned n)
{
    if (card.fd < 0 || card.fsmode) return -EINVAL;
    card_flush(NULL);
    if (card.fd < 0) return -EIO;       /* the flush found the card dead */
    htimer_stop(card.flush_timer);
    close(card.fd);
    card.fd = -1;
    card.suspended = true;
    snprintf(path, n, "%s", card.path);
    return 0;
}
int mmc_resume(void)
{
    if (!card.suspended) return 0;
    card.suspended = false;
    int fd = open(card.path, card.blk ? O_RDWR | O_EXCL | O_DIRECT | O_CLOEXEC : O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        int e = errno;
        LOGE("mmc", "card %s: open again: %s -> card removed (4:\\ gone until the next EL71 start)", card.path, strerror(e));
        st.errors++;
        return -e;
    }
    card.fd = fd;
    return 0;
}

static uint8_t crc7(const uint8_t *d, int n)
{
    uint8_t crc = 0;
    for (int i = 0; i < n; i++)
        for (int b = 7; b >= 0; b--) {
            int in = ((d[i] >> b) & 1) ^ ((crc >> 6) & 1);
            crc = (uint8_t)((crc << 1) & 0x7F);
            if (in) crc ^= 0x09;
        }
    return crc;
}

static void card_make_regs(void)
{
    /* CID: fake manufacturer, product "EL71N", serial from the size */
    static const uint8_t cid0[9] = { 0x1D, 'E', 'N', 'E', 'L', '7', '1', 'N', 0x10 };
    memcpy(card.cid, cid0, 9);
    uint32_t psn = 0x71000000u ^ (uint32_t)(card.size >> 20);
    card.cid[9] = psn >> 24; card.cid[10] = psn >> 16; card.cid[11] = psn >> 8; card.cid[12] = psn;
    card.cid[13] = (2007 - 2000) / 10;
    card.cid[14] = ((2007 % 10) << 4) | 6;
    card.cid[15] = (uint8_t)(crc7(card.cid, 15) << 1 | 1);

    uint8_t *c = card.csd;
    if (card.hc) {
        /* CSD v2.0 (SDHC, as qemu sd_set_csd): capacity = (C_SIZE + 1) * 512 KB, READ/WRITE_BL_LEN 9 */
        uint32_t csize = (uint32_t)(card.size >> 19) - 1;
        c[0] = 0x40; c[1] = 0x0E; c[2] = 0x00; c[3] = 0x32; c[4] = 0x5B; c[5] = 0x59; c[6] = 0x00;
        c[7] = (csize >> 16) & 0x3F;
        c[8] = (csize >> 8) & 0xFF;
        c[9] = csize & 0xFF;
        c[10] = 0x7F; c[11] = 0x80; c[12] = 0x0A; c[13] = 0x40; c[14] = 0x00;
        c[15] = (uint8_t)(crc7(c, 15) << 1 | 1);
        goto scr;
    }
    /* CSD v1 as qemu sd_set_csd (CMULT 9 = C_SIZE_MULT 7), READ_BL_LEN 10 above 1 GB (2 GB SDSC cards) */
    uint64_t sz = card.size > (2048ull << 20) ? (2048ull << 20) : card.size;
    int hb = sz > (1024ull << 20) ? 10 : 9;
    uint32_t csize = (uint32_t)(sz >> (9 + hb));
    csize = csize ? csize - 1 : 0;
    if (csize > 4095) csize = 4095;
    const uint32_t sectsize = (1u << 6) - 1, wpsize = (1u << 8) - 1, cmult = 9;
    c[0] = 0x00; c[1] = 0x26; c[2] = 0x00; c[3] = 0x32; c[4] = 0x5F;
    c[5] = 0x50 | hb;
    c[6] = 0xE0 | ((csize >> 10) & 0x03);
    c[7] = (csize >> 2) & 0xFF;
    c[8] = 0x3F | ((csize << 6) & 0xC0);
    c[9] = 0xFC | ((cmult - 2) >> 1);
    c[10] = 0x40 | (((cmult - 2) << 7) & 0x80) | (sectsize >> 1);
    c[11] = ((sectsize << 7) & 0x80) | (wpsize & 0x7F);
    c[12] = 0x90 | (hb >> 2);
    c[13] = 0x20 | ((hb << 6) & 0xC0);
    c[14] = 0x00;
    c[15] = (uint8_t)(crc7(c, 15) << 1 | 1);

scr:
    /* SCR: SD spec 2.00, 1-bit and 4-bit bus */
    static const uint8_t scr[8] = { 0x02, 0x25, 0x00, 0x00, 0, 0, 0, 0 };
    memcpy(card.scr, scr, 8);
    memset(card.ssr, 0, sizeof card.ssr);
}

static void card_reset(void)
{
    card.state = ST_IDLE;
    card.acmd = card.powered = false;
    card.rca = 0;
    card.blklen = 512;
    card.errs = 0;
    card.dmode = D_NONE;
}

static void card_gone(const char *what, int err);
static bool card_dead_errno(int e);

/* the 2 s flush timer */
static void card_flush(void *o);
static void card_flush_tmr(void *o) { card_flush(o); }

static void card_flush(void *o)
{
    if (card.fd >= 0 && card.dirty) {
        if (fdatasync(card.fd) < 0) {
            int e = errno;
            LOGW("mmc", "fdatasync %s: %s", card.path, strerror(e));
            if (card.blk && card_dead_errno(e)) { card_gone("flush", e); return; }
        }
        card.dirty = false;
    }
}

/* the raw card failed (removed from the Nokia while EL71 runs, or dead): the slot becomes empty, so every later
 * command times out as without a card; the firmware reports its own read/write errors.  Never fatal. */
static void card_gone(const char *what, int err)
{
    if (card.fd < 0) return;
    LOGE("mmc", "%s on %s: %s -> card removed (4:\\ gone until the next EL71 start)", what, card.path, strerror(err));
    close(card.fd);
    card.fd = -1;
    card.dirty = false;
    card.dmode = D_NONE;
    st.errors++;
}
static bool card_dead_errno(int e) { return e == ENOMEDIUM || e == ENODEV || e == ENXIO || e == EIO; }

int mmc_attach(const char *path)
{
    if (card.fd >= 0) { card_flush(NULL); close(card.fd); card.fd = -1; }
    if (card.fsmode) { mmc_fs_stop(); card.fsmode = false; }
    card.path = path;
    card.blk = false;
    card.suspended = false;
    if (!path) return 0;
    struct stat sb;
    if (stat(path, &sb) < 0) { int e = errno; LOGE("mmc", "card %s: %s (slot stays empty)", path, strerror(e)); return -e; }
    uint64_t size = (uint64_t)sb.st_size;
    int fd;
    /* 4:\ as Linux files (mmc_fs.c, EL71_MMC_FS): the partition is mounted by the kernel (helper child), so the card
     * model only answers the bus (presence, CSD size) through a read-only fd without O_EXCL; no block I/O at all */
    if (S_ISDIR(sb.st_mode) || S_ISBLK(sb.st_mode) || S_ISREG(sb.st_mode)) {
        int r = mmc_fs_start(path, S_ISDIR(sb.st_mode), S_ISBLK(sb.st_mode));
        if (r && S_ISDIR(sb.st_mode)) return r;
        if (!r) {
            fd = open(path, O_RDONLY | O_CLOEXEC | (S_ISDIR(sb.st_mode) ? O_DIRECTORY : 0));
            if (fd < 0) { int e = errno; mmc_fs_stop(); LOGE("mmc", "card %s: %s", path, strerror(e)); return -e; }
            if (S_ISBLK(sb.st_mode)) {
                if (ioctl(fd, BLKGETSIZE64, &size) < 0) size = 0;
                card.blk = true;
            } else if (S_ISDIR(sb.st_mode)) {
                struct statvfs v;
                size = fstatvfs(fd, &v) ? 0 : (uint64_t)v.f_blocks * v.f_frsize;
                if (size > (uint64_t)MMC_MAX_MB << 20) size = (uint64_t)MMC_MAX_MB << 20;
                if (size < (uint64_t)MMC_MIN_MB << 20) size = (uint64_t)MMC_MIN_MB << 20;
            }
            card.fsmode = true;
            goto opened;
        }
        if (r != -EPERM) LOGW("mmc", "card %s: Linux file mode failed (%s), block level instead", path, strerror(-r));
    }
    if (S_ISBLK(sb.st_mode)) {
        /* raw card: O_EXCL = refused (EBUSY) while the card or one of its partitions is mounted (KaiOS/vold), and
         * nobody can mount it while EL71 holds it; O_DIRECT = no page cache, errors (card pulled) seen at once */
        fd = open(path, O_RDWR | O_EXCL | O_DIRECT | O_CLOEXEC);
        if (fd < 0) {
            int e = errno;
            LOGE("mmc", "SD card %s: %s%s (slot stays empty)", path, strerror(e),
                 e == EBUSY ? " - still mounted by KaiOS?" : "");
            return -e;
        }
        if (ioctl(fd, BLKGETSIZE64, &size) < 0) {
            int e = errno; LOGE("mmc", "SD card %s: size: %s (slot stays empty)", path, strerror(e)); close(fd); return -e;
        }
        if (size > (uint64_t)MMC_MAX_MB << 20) {
            LOGE("mmc", "SD card %s: %llu MB, EL71 handles at most %u MB (SDHC; SDXC is not supported), slot stays empty", path,
                 (unsigned long long)(size >> 20), MMC_MAX_MB);
            close(fd);
            return -EFBIG;
        }
        card.blk = true;
    } else {
        fd = open(path, O_RDWR | O_CLOEXEC);
        if (fd < 0) { int e = errno; LOGE("mmc", "card image %s: %s (slot stays empty)", path, strerror(e)); return -e; }
    }
    if (size < (uint64_t)MMC_MIN_MB << 20) {
        LOGE("mmc", "card %s: too small (%llu bytes; at least %u MB), slot stays empty", path,
             (unsigned long long)size, MMC_MIN_MB);
        close(fd);
        return -EINVAL;
    }
opened:
    card.fd = fd;
    card.size = size;
    if (card.size > (uint64_t)MMC_MAX_MB << 20) {
        LOGW("mmc", "card image %s: %llu MB, only the first %u MB are visible (SDHC limit)", path,
             (unsigned long long)(card.size >> 20), MMC_MAX_MB);
        card.size = (uint64_t)MMC_MAX_MB << 20;
    }
    /* above 2 GB: SDHC, capacity in whole 512 KB units (CSD v2.0); SDSC exactly as before */
    card.hc = card.size > (uint64_t)MMC_SDSC_MB << 20;
    if (card.hc) card.size &= ~((1ull << 19) - 1);
    card_make_regs();
    card_reset();
    LOGI("mmc", "memory card 4:\\ = %s (%s, %llu MB, %s)", path, card.fsmode ? "Linux files" : card.blk ? "SD card of the Nokia, raw" : "image",
         (unsigned long long)(card.size >> 20), card.hc ? "SDHC" : "SDSC");
    return 0;
}

static uint32_t r1(uint32_t state_before)
{
    uint32_t v = card.errs | CS_READY_FOR_DATA | state_before << CS_STATE_SHIFT | (card.acmd ? CS_APP_CMD : 0);
    card.errs = 0;
    return v;
}

static void card_queue(int mode, uint64_t addr, bool multi, unsigned cmd)
{
    card.dmode = mode;
    card.daddr = addr;
    card.dmulti = multi;
    card.dsmall = false;
    card.dcmd = cmd;
}
static void card_queue_small(const uint8_t *p, uint32_t n, unsigned cmd)
{
    card.dmode = D_READ;
    card.dsmall = true;
    card.dsrc = p;
    card.dsrc_len = n;
    card.dmulti = false;
    card.dcmd = cmd;
}

/* One command.  Returns the response type, fills resp[0..3] (resp[0] = bits 127..96 for R2). */
static int card_command(unsigned cmd, uint32_t arg, uint32_t resp[4])
{
    int s = card.state;
    bool app = card.acmd;
    card.acmd = false;
    st.cmds++;
    if (app) {
        card.acmd = true;          /* APP_CMD stays set in the ACMD's own R1 */
        switch (cmd) {
        case 6:                    /* SET_BUS_WIDTH */
            if (s != ST_TRAN) break;
            resp[0] = r1(s); card.acmd = false; return R_SHORT;
        case 13:                   /* SD_STATUS: 64 bytes */
            if (s != ST_TRAN) break;
            resp[0] = r1(s); card.acmd = false;
            card_queue_small(card.ssr, sizeof card.ssr, cmd); card.state = ST_DATA;
            return R_SHORT;
        case 22: {                 /* SEND_NUM_WR_BLOCKS */
            if (s != ST_TRAN) break;
            static uint8_t nwb[4];
            resp[0] = r1(s); card.acmd = false;
            card_queue_small(nwb, 4, cmd); card.state = ST_DATA;
            return R_SHORT;
        }
        case 23: case 42:          /* SET_WR_BLK_ERASE_COUNT, SET_CLR_CARD_DETECT */
            if (s != ST_TRAN) break;
            resp[0] = r1(s); card.acmd = false; return R_SHORT;
        case 41:                   /* SD_SEND_OP_COND (R3) */
            card.acmd = false;
            if (s != ST_IDLE) return R_NONE;
            /* SDHC: a host without HCS (arg bit 30; firmware without the SDHC patch) gets "busy" for ever */
            if ((arg & 0x00FFFFFF) && (!card.hc || (arg & OCR_HCS))) card.powered = true;
            else if (card.hc && (arg & 0x00FFFFFF) && log_once(0x4D4D434843530000ull))
                LOGW("mmc", "SDHC card (%llu MB): the firmware does not send HCS (no SDHC patch?) -> card stays busy, 4:\\ empty",
                     (unsigned long long)(card.size >> 20));
            resp[0] = 0x00FF8000u | (card.powered ? OCR_BUSY_DONE : 0) | (card.powered && card.hc ? OCR_CCS : 0);
            if (card.powered) card.state = ST_READY;
            return R_SHORT;
        case 51:                   /* SEND_SCR: 8 bytes */
            if (s != ST_TRAN) break;
            resp[0] = r1(s); card.acmd = false;
            card_queue_small(card.scr, sizeof card.scr, cmd); card.state = ST_DATA;
            return R_SHORT;
        default:
            break;
        }
        card.acmd = false;
        /* not an ACMD (or wrong state): handled as the normal command below */
    }
    switch (cmd) {
    case 0:                        /* GO_IDLE_STATE */
        card_reset();
        return R_NONE;
    case 2:                        /* ALL_SEND_CID (R2) */
        if (s != ST_READY) return R_NONE;
        card.state = ST_IDENT;
        goto cid;
    case 3:                        /* SEND_RELATIVE_ADDR (R6) */
        if (s != ST_IDENT && s != ST_STBY) return R_NONE;
        card.rca += 0x4567;
        card.state = ST_STBY;
        {
            uint32_t cs = r1(s);
            resp[0] = (uint32_t)card.rca << 16 | ((cs >> 8) & 0xC000) | ((cs >> 6) & 0x2000) | (cs & 0x1FFF);
        }
        return R_SHORT;
    case 4:                        /* SET_DSR */
        return R_NONE;
    case 7:                        /* SELECT/DESELECT_CARD (R1b) */
        if ((arg >> 16) == card.rca) {
            if (s != ST_STBY && s != ST_DIS) break;
            card.state = s == ST_STBY ? ST_TRAN : ST_PRG;
            resp[0] = r1(s);
            return R_SHORT;
        }
        if (s == ST_TRAN || s == ST_DATA || s == ST_PRG) card.state = s == ST_PRG ? ST_DIS : ST_STBY;
        return R_NONE;             /* deselected card does not answer */
    case 8:                        /* SEND_IF_COND (R7): SD v2 card */
        if (s != ST_IDLE) break;
        resp[0] = arg & 0xFFF;
        return R_SHORT;
    case 9:                        /* SEND_CSD (R2) */
    case 10:                       /* SEND_CID (R2) */
        if (s != ST_STBY || (arg >> 16) != card.rca) return R_NONE;
        if (cmd == 10) goto cid;
        for (int i = 0; i < 4; i++)
            resp[i] = (uint32_t)card.csd[4 * i] << 24 | card.csd[4 * i + 1] << 16 | card.csd[4 * i + 2] << 8 | card.csd[4 * i + 3];
        resp[3] &= ~1u;
        return R_LONG;
    case 12:                       /* STOP_TRANSMISSION (R1b) */
        if (s != ST_DATA && s != ST_RCV) break;
        card.state = ST_TRAN;
        card.dmode = D_NONE;
        resp[0] = r1(s);
        return R_SHORT;
    case 13:                       /* SEND_STATUS */
        if ((arg >> 16) != card.rca || s < ST_STBY) return R_NONE;
        resp[0] = r1(s);
        return R_SHORT;
    case 15:                       /* GO_INACTIVE_STATE */
        return R_NONE;
    case 16:                       /* SET_BLOCKLEN */
        if (s != ST_TRAN) break;
        if (card.hc) { if (arg != 512) card.errs |= CS_BLOCK_LEN_ERROR; }   /* SDHC: fixed 512 */
        else if (arg == 0 || arg > 512) card.errs |= CS_BLOCK_LEN_ERROR;
        else card.blklen = arg;
        resp[0] = r1(s);
        return R_SHORT;
    case 17: case 18:              /* READ_SINGLE_BLOCK / READ_MULTIPLE_BLOCK */
    case 24: case 25: {            /* WRITE_BLOCK / WRITE_MULTIPLE_BLOCK */
        if (s != ST_TRAN) break;
        uint64_t addr = card.hc ? (uint64_t)arg << 9 : arg;   /* SDHC: block number, SDSC: byte address */
        if (addr >= card.size) {
            card.errs |= CS_OUT_OF_RANGE | CS_ADDRESS_ERROR;
            LOGW("mmc", "CMD%u address %08x beyond the card (%llu MB)", cmd, arg, (unsigned long long)(card.size >> 20));
            st.errors++;
            resp[0] = r1(s);
            return R_SHORT;
        }
        resp[0] = r1(s);
        if (cmd < 24) { card_queue(D_READ, addr, cmd == 18, cmd); card.state = ST_DATA; }
        else { card_queue(D_WRITE, addr, cmd == 25, cmd); card.state = ST_RCV; }
        return R_SHORT;
    }
    case 32: case 33:              /* ERASE_WR_BLK_START/END */
        if (s != ST_TRAN) break;
        resp[0] = r1(s);
        return R_SHORT;
    case 38:                       /* ERASE (R1b): contents left as they are (allowed: erased data is 0 or 1) */
        if (s != ST_TRAN) break;
        resp[0] = r1(s);
        return R_SHORT;
    case 55:                       /* APP_CMD */
        if (s != ST_IDLE && (arg >> 16) != card.rca) return R_NONE;
        card.acmd = true;
        resp[0] = r1(s);
        return R_SHORT;
    default:
        break;
    }
    /* illegal in this state, or not supported (CMD1 = MMC, CMD42 lock, ...): no response */
    card.errs |= CS_ILLEGAL_COMMAND;
    if (log_once(0x4D4D430000000000ull | (uint64_t)cmd << 8 | (unsigned)s))
        LOGI("mmc", "%sCMD%u arg %08x in state %d: no response", app ? "A" : "", cmd, arg, s);
    return R_NONE;
cid:
    for (int i = 0; i < 4; i++)
        resp[i] = (uint32_t)card.cid[4 * i] << 24 | card.cid[4 * i + 1] << 16 | card.cid[4 * i + 2] << 8 | card.cid[4 * i + 3];
    resp[3] &= ~1u;
    return R_LONG;
}

/* ---------------------------------------------------------------- MMCI wrapper */
static pmod_clc_t mmci_clc;
static uint32_t mmci_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = 0;
    if (a == MMCI_CLC) v = pmod_clc_get(&mmci_clc);
    else if (a == MMCI_ID) v = 0xF041C022;
    else if (log_once(0x7300000000ull | a)) LOGI("mmc", "read of unknown MMCI reg +%03x pc=%08x", a, bus_cur_pc);
    return pmod_rd_sub(v, off, size);
}
static void mmci_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (a == MMCI_CLC) pmod_clc_set(&mmci_clc, pmod_wr_sub(pmod_clc_get(&mmci_clc), off, val, size));
    else if (log_once(0x7300000001ull | (uint64_t)a << 1))
        LOGI("mmc", "write of unknown MMCI reg +%03x <- %x pc=%08x", a, val, bus_cur_pc);
}
static const mmio_ops_t mmci_ops = { mmci_read, mmci_write };

/* ---------------------------------------------------------------- MCI (PL180) */
static const uint8_t mci_id[8] = { 0x80, 0x11, 0x04, 0x00, 0x0d, 0xf0, 0x05, 0xb1 };   /* PL180 PeriphID/PCellID */
static struct {
    uint32_t power, clock, arg, cmd, respcmd, resp[4], datatimer, datalength, datactrl, status, mask[2];
    bool irq, cmd_pending, read_armed, data_active, data_read;
    uint32_t dlen, dpos;
    htimer_t *cmd_timer;
    uint8_t buf[65536] __attribute__((aligned(4096)));   /* O_DIRECT on a raw card */
} mci;

static void mci_update_irq(void)
{
    bool lv = (mci.status & mci.mask[0]) != 0;
    if (lv != mci.irq) { mci.irq = lv; irq_set(PMB8876_MCI_IRQ, lv); }
}

static void mci_data_done(void)
{
    mci.data_active = false;
    mci.status &= ~(MCI_STATUS_RXACTIVE | MCI_STATUS_TXACTIVE | MCI_STATUS_RXDATAAVLBL | MCI_STATUS_TXFIFOEMPTY);
    mci.status |= MCI_STATUS_DATAEND | MCI_STATUS_DATABLOCKEND;
    if (!card.dmulti && (card.state == ST_DATA || card.state == ST_RCV)) {
        card.state = ST_TRAN;
        card.dmode = D_NONE;
    }
}

static void mci_write_back(void)
{
    if (card.fd < 0 || card.dmode != D_WRITE) { mci.status |= MCI_STATUS_DATACRCFAIL; return; }
    uint32_t n = mci.dlen;
    if (card.daddr + n > card.size) n = card.daddr < card.size ? (uint32_t)(card.size - card.daddr) : 0;
    if (card.blk && ((card.daddr | n) & 511)) {
        LOGE("mmc", "write %u bytes at %llu: not whole sectors (raw card), refused", n, (unsigned long long)card.daddr);
        mci.status |= MCI_STATUS_DATACRCFAIL;
        st.errors++;
        n = 0;
    }
    ssize_t w = n ? pwrite(card.fd, mci.buf, n, (off_t)card.daddr) : 0;
    if (w != (ssize_t)n) {
        int e = w < 0 ? errno : EIO;
        LOGE("mmc", "write %u bytes at %llu to %s: %s", n, (unsigned long long)card.daddr, card.path,
             w < 0 ? strerror(e) : "short write");
        mci.status |= MCI_STATUS_DATACRCFAIL;
        st.errors++;
        if (card.blk && card_dead_errno(e)) { card_gone("write", e); return; }
    }
    MLOG("W lba %llu x%u CMD%u", (unsigned long long)(card.daddr >> 9), mci.dlen >> 9, card.dcmd);
    card.daddr += mci.dlen;
    st.bytes_written += mci.dlen;
    st.blocks_written += (mci.dlen + 511) / 512;
    card.dirty = true;
    htimer_mod_in(card.flush_timer, MCI_FLUSH_NS);
}

static void mci_data_start(void)
{
    if (!(mci.datactrl & MCI_DATACTRL_ENABLE) || mci.data_active) return;
    mci.data_read = (mci.datactrl & MCI_DATACTRL_DIRECTION) != 0;
    mci.dlen = mci.datalength;
    mci.dpos = 0;
    if (!mci.dlen) return;
    int want = mci.data_read ? D_READ : D_WRITE;
    if (card.fd < 0 || card.fsmode || card.dmode != want) {
        /* the card has nothing to send / is not receiving: no start bit -> data timeout */
        mci.status |= MCI_STATUS_DATATIMEOUT;
        if (log_once(0x4D4D430100000000ull | (unsigned)want))
            LOGW("mmc", "data %s of %u bytes without a card transfer (state %d)", mci.data_read ? "read" : "write",
                 mci.dlen, card.state);
        return;
    }
    mci.data_active = true;
    if (mci.data_read) {
        if (card.dsmall) {
            memset(mci.buf, 0, mci.dlen);
            memcpy(mci.buf, card.dsrc, card.dsrc_len < mci.dlen ? card.dsrc_len : mci.dlen);
        } else {
            uint32_t n = mci.dlen;
            if (card.daddr + n > card.size) n = card.daddr < card.size ? (uint32_t)(card.size - card.daddr) : 0;
            if (card.blk && ((card.daddr | n) & 511)) {
                LOGE("mmc", "read %u bytes at %llu: not whole sectors (raw card), refused", n,
                     (unsigned long long)card.daddr);
                n = 0;
                mci.status |= MCI_STATUS_DATACRCFAIL;
                st.errors++;
            }
            ssize_t r = n ? pread(card.fd, mci.buf, n, (off_t)card.daddr) : 0;
            if (r < 0) {
                int e = errno;
                LOGE("mmc", "read %u bytes at %llu from %s: %s", n, (unsigned long long)card.daddr, card.path,
                     strerror(e));
                mci.status |= MCI_STATUS_DATACRCFAIL;
                st.errors++;
                r = 0;
                if (card.blk && card_dead_errno(e)) card_gone("read", e);
            }
            if ((uint32_t)r < mci.dlen) memset(mci.buf + r, 0, mci.dlen - (uint32_t)r);
            MLOG("R lba %llu x%u CMD%u", (unsigned long long)(card.daddr >> 9), mci.dlen >> 9, card.dcmd);
            card.daddr += mci.dlen;
            st.bytes_read += mci.dlen;
            st.blocks_read += (mci.dlen + 511) / 512;
        }
        mci.status |= MCI_STATUS_RXACTIVE | MCI_STATUS_RXDATAAVLBL;
    } else {
        mci.status |= MCI_STATUS_TXACTIVE | MCI_STATUS_TXFIFOEMPTY;
    }
    dmac_kick();
}

static uint32_t mci_pop(unsigned w)
{
    if (!mci.data_active || !mci.data_read) { mci.status |= MCI_STATUS_RXOVERRUN; return 0; }
    uint32_t v = 0;
    for (unsigned i = 0; i < w && mci.dpos < mci.dlen; i++) v |= (uint32_t)mci.buf[mci.dpos++] << (8 * i);
    if (mci.dpos >= mci.dlen) mci_data_done();
    return v;
}

static void mci_push(uint32_t v, unsigned w)
{
    if (!mci.data_active || mci.data_read) { mci.status |= MCI_STATUS_TXUNDERRUN; return; }
    for (unsigned i = 0; i < w && mci.dpos < mci.dlen; i++) mci.buf[mci.dpos++] = (uint8_t)(v >> (8 * i));
    if (mci.dpos >= mci.dlen) {
        mci_write_back();
        mci_data_done();
    }
}

/* DMAC side (peripheral = flow controller; widths are 4 on EL71, counted in words) */
static uint32_t d_rx_avail(void *o)
{
    return mci.data_active && mci.data_read && (mci.datactrl & MCI_DATACTRL_DMAENABLE) ? (mci.dlen - mci.dpos + 3) / 4 : 0;
}
static uint32_t d_rx_pop(void *o, unsigned width)
{
    uint32_t v = mci_pop(width);
    mci_update_irq();
    return v;
}
static uint32_t d_tx_want(void *o)
{
    return mci.data_active && !mci.data_read && (mci.datactrl & MCI_DATACTRL_DMAENABLE) ? (mci.dlen - mci.dpos + 3) / 4 : 0;
}
static void d_tx_push(void *o, uint32_t v, unsigned width)
{
    mci_push(v, width);
    mci_update_irq();
}
static bool d_tx_last(void *o) { return !mci.data_active; }
static const dmac_periph_t mci_dma = { "MCI", d_tx_want, d_tx_push, d_tx_last, d_rx_avail, d_rx_pop, NULL };

static void mci_do_command(void)
{
    unsigned cmd = mci.cmd & MCI_COMMAND_CMDINDEX;
    uint32_t r[4] = { 0, 0, 0, 0 };
    int rt = card.fd >= 0 ? card_command(cmd, mci.arg, r) : R_NONE;
    mci.respcmd = cmd;
    if (mci.cmd & MCI_COMMAND_RESPONSE) {
        bool lng = (mci.cmd & MCI_COMMAND_LONGRSP) != 0;
        if (rt == R_NONE || (rt == R_SHORT) == lng) {
            mci.status |= MCI_STATUS_CMDTIMEOUT;
            MLOG("CMD%u %08x: timeout", cmd, mci.arg);
            return;
        }
        memcpy(mci.resp, r, sizeof r);
        mci.status |= MCI_STATUS_CMDRESPEND;
        MLOG("CMD%u %08x: %08x %08x %08x %08x", cmd, mci.arg, r[0], r[1], r[2], r[3]);
    } else {
        mci.status |= MCI_STATUS_CMDSENT;
        MLOG("CMD%u %08x: sent", cmd, mci.arg);
    }
}

static void mci_cmd_done(void *o)
{
    if (!mci.cmd_pending) return;
    mci.cmd_pending = false;
    mci.status &= ~MCI_STATUS_CMDACTIVE;
    mci_do_command();
    if (mci.read_armed) {                  /* a read enabled before the command starts now */
        mci.read_armed = false;
        if (!(mci.status & (MCI_STATUS_CMDTIMEOUT | MCI_STATUS_CMDCRCFAIL))) mci_data_start();
    }
    mci_update_irq();
}

static uint32_t mci_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = 0;
    if (a >= 0xFE0) return mci_id[(a - 0xFE0) / 4];
    if (a >= MCI_FIFO_LO && a < MCI_FIFO_HI) {
        v = mci_pop(4);
        mci_update_irq();
        return v;
    }
    switch (a) {
    case MCI_POWER: v = mci.power; break;
    case MCI_CLOCK: v = mci.clock; break;
    case MCI_ARGUMENT: v = mci.arg; break;
    case MCI_COMMAND: v = mci.cmd; break;
    case MCI_RESPCMD: v = mci.respcmd; break;
    case MCI_RESPONSE0: v = mci.resp[0]; break;
    case MCI_RESPONSE1: v = mci.resp[1]; break;
    case MCI_RESPONSE2: v = mci.resp[2]; break;
    case MCI_RESPONSE3: v = mci.resp[3]; break;
    case MCI_DATATIMER: v = mci.datatimer; break;
    case MCI_DATALENGTH: v = mci.datalength; break;
    case MCI_DATACTRL: v = mci.datactrl; break;
    case MCI_DATACNT: v = mci.data_active ? mci.dlen - mci.dpos : 0; break;
    case MCI_STATUS: v = mci.status; break;
    case MCI_MASK0: v = mci.mask[0]; break;
    case MCI_MASK1: v = mci.mask[1]; break;
    case MCI_FIFOCNT: v = mci.data_active ? (mci.dlen - mci.dpos + 3) / 4 : 0; break;
    default:
        if (log_once(0x7301000000ull | a)) LOGI("mmc", "read of unknown MCI reg +%03x pc=%08x", a, bus_cur_pc);
        break;
    }
    return pmod_rd_sub(v, off, size);
}

static void mci_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (a >= 0xFE0) return;
    if (a >= MCI_FIFO_LO && a < MCI_FIFO_HI) {
        mci_push(val, 4);
        mci_update_irq();
        return;
    }
    uint32_t v = pmod_wr_sub(mci_read(NULL, a, 4), off, val, size);
    switch (a) {
    case MCI_POWER: mci.power = v & 0xFF; break;
    case MCI_CLOCK: mci.clock = v & 0xFFF; break;
    case MCI_ARGUMENT: mci.arg = v; break;
    case MCI_COMMAND:
        mci.cmd = v & 0x7FF;
        if (!(mci.cmd & MCI_COMMAND_ENABLE)) {
            mci.cmd_pending = false;
            mci.status &= ~MCI_STATUS_CMDACTIVE;
            htimer_stop(mci.cmd_timer);
        } else if (card.fd < 0) {
            /* empty slot: answered at once (no response -> timeout) */
            mci_do_command();
            if (mci.read_armed) mci.read_armed = false;
            if (log_once(0x7301000002ull))
                LOGI("mmc", "first SD command CMD%u: no card in the slot -> CmdTimeOut", mci.cmd & 0x3F);
        } else {
            mci.cmd_pending = true;
            mci.status |= MCI_STATUS_CMDACTIVE;
            htimer_mod_in(mci.cmd_timer, MCI_CMD_DELAY_NS);
        }
        break;
    case MCI_DATATIMER: mci.datatimer = v; break;
    case MCI_DATALENGTH: mci.datalength = v & 0xFFFF; break;
    case MCI_DATACTRL:
        mci.datactrl = v & 0xFF;
        if (!(mci.datactrl & MCI_DATACTRL_ENABLE)) {
            mci.data_active = false;
            mci.read_armed = false;
            mci.status &= ~(MCI_STATUS_RXACTIVE | MCI_STATUS_TXACTIVE | MCI_STATUS_RXDATAAVLBL | MCI_STATUS_TXFIFOEMPTY);
        } else if (mci.datactrl & MCI_DATACTRL_DIRECTION) {
            /* read: the card sends only after the command (written before CMD17/18); if the card already has a
             * read queued (DATACTRL after the response), start now */
            if (!mci.data_active) {
                if (!mci.cmd_pending && card.fd >= 0 && card.dmode == D_READ) mci_data_start();
                else mci.read_armed = true;
            }
        } else {
            mci_data_start();
        }
        break;
    case MCI_CLEAR: mci.status &= ~(v & MCI_ST_STATIC_MASK); break;
    case MCI_MASK0: mci.mask[0] = v; break;
    case MCI_MASK1: mci.mask[1] = v; break;
    default:
        if (a < MCI_FIFO_LO && log_once(0x7301000001ull | (uint64_t)a << 4))
            LOGI("mmc", "write of unknown MCI reg +%03x <- %x pc=%08x", a, val, bus_cur_pc);
        break;
    }
    mci_update_irq();
}
static const mmio_ops_t mci_ops = { mci_read, mci_write };

/* ---------------------------------------------------------------- registration */
static void mmc_reset(void)
{
    pmod_clc_init(&mmci_clc);
    if (mci.irq) irq_set(PMB8876_MCI_IRQ, 0);
    if (mci.cmd_timer) htimer_stop(mci.cmd_timer);
    htimer_t *t = mci.cmd_timer;
    memset(&mci, 0, offsetof(typeof(mci), buf));
    mci.cmd_timer = t;
    if (card.fd >= 0) card_reset();
}

static int mmc_init(void)
{
    mlog = getenv("EL71_MMC_LOG") && *getenv("EL71_MMC_LOG") == '1';
    mci.cmd_timer = htimer_new("mci-cmd", mci_cmd_done, NULL);
    card.flush_timer = htimer_new("mmc-flush", card_flush_tmr, NULL);
    if (mmio_map(PMB8876_MMCI_BASE, 0x1000, &mmci_ops, NULL, "mmci")) return -1;
    if (mmio_map(PMB8876_MCI_BASE, MCI_IO_SIZE, &mci_ops, NULL, "mci")) return -1;
    dmac_periph_register_sel(MCI_DMA_LINE_A, 1, &mci_dma);
    dmac_periph_register_sel(MCI_DMA_LINE_B, 1, &mci_dma);
    if (mmc_opt_path) mmc_attach(mmc_opt_path);
    mmc_reset();
    return 0;
}

static void mmc_fini(void)
{
    card_flush(NULL);
    if (st.cmds || card.fd >= 0)
        LOGI("mmc", "card %s: %llu commands, %llu blocks read, %llu written, %llu errors", card.fd >= 0 ? card.path : "(none)",
             (unsigned long long)st.cmds, (unsigned long long)st.blocks_read, (unsigned long long)st.blocks_written,
             (unsigned long long)st.errors);
}

EL71_DEVICE(mmc, .init = mmc_init, .reset = mmc_reset, .fini = mmc_fini, .prio = 31);

/* ---------------------------------------------------------------- formatter (el71run --mmc FILE --mmc-format MB) */
static void put16(uint8_t *p, unsigned v) { p[0] = v; p[1] = v >> 8; }
static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void chs(uint8_t *p, uint32_t lba)
{
    uint32_t c = lba / (255 * 63), h = (lba / 63) % 255, s = lba % 63 + 1;
    if (c > 1023) { c = 1023; h = 254; s = 63; }
    p[0] = h; p[1] = (uint8_t)(s | ((c >> 2) & 0xC0)); p[2] = c & 0xFF;
}

/* above 2 GB (SDHC): MBR + FAT32 (type 0x0C) at 1 MiB, 32 KB clusters (32 GB = ~1M clusters: the firmware's free-space
 * count reads the whole FAT), root directory = cluster 2, FSInfo + backup boot sector.  Sparse file (ftruncate): the
 * space is NOT reserved (the phone's /data cannot hold such a card; the host fills it as the firmware writes). */
static int format_fat32(const char *path, unsigned mb, int force)
{
    const uint32_t total = mb * 2048u, start = 2048, part = total - start, rsv = 32, nfat = 2;
    uint32_t spc = 64, fatsz = 0, clusters = 0;
    for (;;) {
        fatsz = 1;
        for (int i = 0; i < 8; i++) {
            clusters = (part - rsv - nfat * fatsz) / spc;
            fatsz = ((clusters + 2) * 4 + 511) / 512;
        }
        clusters = (part - rsv - nfat * fatsz) / spc;
        if (clusters >= 65525 + 16 || spc == 8) break;
        spc /= 2;
    }
    if (clusters < 65525 || clusters > 0x0FFFFFF5) { LOGE("mmc", "%u MB: no FAT32 layout (%u clusters)", mb, clusters); return -EINVAL; }

    struct stat sb;
    if (stat(path, &sb) == 0 && !S_ISREG(sb.st_mode)) {
        LOGE("mmc", "%s is not a regular file: not formatted", path);
        return -EINVAL;
    }
    int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC | (force ? O_TRUNC : O_EXCL), 0644);
    if (fd < 0) { int e = errno; LOGE("mmc", "create %s: %s", path, strerror(e)); return -e; }
    int rc = 0;
    if (ftruncate(fd, (off_t)total * 512) < 0) { rc = -errno; LOGE("mmc", "%s: size %u MB: %s", path, mb, strerror(errno)); goto fail; }
    const uint32_t fat0 = start + rsv, data0 = fat0 + nfat * fatsz;
    uint8_t s[512];
    /* the file is new or truncated (all zero): only the non-zero sectors are written */
    memset(s, 0, sizeof s);
    uint8_t *pe = s + 446;
    chs(pe + 1, start);
    pe[4] = 0x0C;                                          /* FAT32, LBA */
    chs(pe + 5, total - 1);
    put32(pe + 8, start);
    put32(pe + 12, part);
    s[510] = 0x55; s[511] = 0xAA;
    if (pwrite(fd, s, 512, 0) != 512) rc = -EIO;
    /* boot sector (+ backup at 6) */
    memset(s, 0, sizeof s);
    s[0] = 0xEB; s[1] = 0x58; s[2] = 0x90;
    memcpy(s + 3, "MSDOS5.0", 8);
    put16(s + 11, 512);
    s[13] = (uint8_t)spc;
    put16(s + 14, rsv);
    s[16] = (uint8_t)nfat;
    s[21] = 0xF8;
    put16(s + 24, 63);
    put16(s + 26, 255);
    put32(s + 28, start);
    put32(s + 32, part);
    put32(s + 36, fatsz);
    put32(s + 44, 2);                                      /* root directory cluster */
    put16(s + 48, 1);                                      /* FSInfo sector */
    put16(s + 50, 6);                                      /* backup boot sector */
    s[64] = 0x80;
    s[66] = 0x29;
    put32(s + 67, (uint32_t)time(NULL) ^ 0xE171u);
    memcpy(s + 71, "EL71CARD   ", 11);
    memcpy(s + 82, "FAT32   ", 8);
    s[510] = 0x55; s[511] = 0xAA;
    for (int k = 0; k < 2 && !rc; k++)
        if (pwrite(fd, s, 512, (off_t)(start + 6 * k) * 512) != 512) rc = -EIO;
    /* FSInfo (+ backup at 7): free count and next free "unknown" - the firmware never updates them, a count would go
     * stale with its first write (fsck.fat: "free cluster summary wrong") */
    memset(s, 0, sizeof s);
    put32(s, 0x41615252);
    put32(s + 484, 0x61417272);
    put32(s + 488, 0xFFFFFFFFu);
    put32(s + 492, 0xFFFFFFFFu);
    put32(s + 508, 0xAA550000);
    for (int k = 0; k < 2 && !rc; k++)
        if (pwrite(fd, s, 512, (off_t)(start + 1 + 6 * k) * 512) != 512) rc = -EIO;
    /* sectors 2 of both boot regions carry the 55AA signature too (as mkfs.fat) */
    memset(s, 0, sizeof s);
    s[510] = 0x55; s[511] = 0xAA;
    for (int k = 0; k < 2 && !rc; k++)
        if (pwrite(fd, s, 512, (off_t)(start + 2 + 6 * k) * 512) != 512) rc = -EIO;
    /* both FATs: media, end-of-chain (clean), root directory = one cluster, end of chain */
    memset(s, 0, sizeof s);
    put32(s, 0x0FFFFFF8); put32(s + 4, 0x0FFFFFFF); put32(s + 8, 0x0FFFFFFF);
    for (uint32_t f = 0; f < nfat && !rc; f++)
        if (pwrite(fd, s, 512, (off_t)(fat0 + f * fatsz) * 512) != 512) rc = -EIO;
    /* root directory: volume label */
    memset(s, 0, sizeof s);
    memcpy(s, "EL71CARD   ", 11);
    s[11] = 0x08;
    if (!rc && pwrite(fd, s, 512, (off_t)data0 * 512) != 512) rc = -EIO;
    if (!rc && fsync(fd) < 0) rc = -errno;
    if (rc) { LOGE("mmc", "%s: write failed (%d)", path, rc); goto fail; }
    close(fd);
    LOGI("mmc", "%s: %u MB card (SDHC), FAT32, %u clusters of %u KB (sparse: space not reserved)", path, mb, clusters,
         spc / 2);
    return 0;
fail:
    close(fd);
    unlink(path);
    return rc;
}

int mmc_format(const char *path, unsigned mb, int force)
{
    if (mb < MMC_MIN_MB || mb > MMC_MAX_MB) { LOGE("mmc", "card size %u MB: allowed %u..%u", mb, MMC_MIN_MB, MMC_MAX_MB); return -EINVAL; }
    if (mb > MMC_SDSC_MB) return format_fat32(path, mb, force);
    if (mb > 1024 && (mb & 1)) mb++;                       /* above 1 GB the CSD counts 512 KB units */
    const uint32_t total = mb * 2048u, start = 2048, part = total - start;
    const uint32_t rsv = 1, nfat = 2, rootent = 512, rootsec = rootent * 32 / 512;
    uint32_t spc = mb > 1024 ? 64 : 32, fatsz = 0, clusters = 0;
    for (;;) {
        /* FAT size by fixed point: clusters = (part - rsv - root - 2*fat) / spc, fat = ceil((clusters+2)*2/512) */
        fatsz = 1;
        for (int i = 0; i < 8; i++) {
            clusters = (part - rsv - rootsec - nfat * fatsz) / spc;
            fatsz = ((clusters + 2) * 2 + 511) / 512;
        }
        clusters = (part - rsv - rootsec - nfat * fatsz) / spc;
        if (clusters >= 4200 || spc == 1) break;
        spc /= 2;
    }
    if (clusters < 4085 || clusters > 65524) { LOGE("mmc", "%u MB: no FAT16 layout (%u clusters)", mb, clusters); return -EINVAL; }

    struct stat sb;
    if (stat(path, &sb) == 0 && !S_ISREG(sb.st_mode)) {   /* never a raw card (/dev/block/...): no truncate/unlink */
        LOGE("mmc", "%s is not a regular file: not formatted", path);
        return -EINVAL;
    }
    int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC | (force ? O_TRUNC : O_EXCL), 0644);
    if (fd < 0) { int e = errno; LOGE("mmc", "create %s: %s", path, strerror(e)); return -e; }
    int rc = 0;
    const off_t bytes = (off_t)total * 512;
    int e = posix_fallocate(fd, 0, bytes);
    if (e == ENOSPC) { LOGE("mmc", "%s: no space for %u MB", path, mb); rc = -e; goto fail; }
    if (e && ftruncate(fd, bytes) < 0) { rc = -errno; LOGE("mmc", "%s: size %u MB: %s", path, mb, strerror(errno)); goto fail; }

    /* metadata area: LBA 0 .. end of the root directory; everything else is zero already */
    uint32_t meta = start + rsv + nfat * fatsz + rootsec;
    uint8_t *z = calloc(1, 64 * 1024);
    if (!z) { rc = -ENOMEM; goto fail; }
    for (uint64_t o = 0; o < (uint64_t)meta * 512 && !rc; o += 64 * 1024) {
        size_t n = (uint64_t)meta * 512 - o < 64 * 1024 ? (size_t)((uint64_t)meta * 512 - o) : 64 * 1024;
        if (pwrite(fd, z, n, (off_t)o) != (ssize_t)n) rc = -EIO;
    }
    free(z);
    uint8_t s[512];
    /* MBR: one partition, FAT16 (LBA-addressed type 0x06; 0x04 below 32 MB) */
    memset(s, 0, sizeof s);
    uint8_t *pe = s + 446;
    pe[0] = 0x00;
    chs(pe + 1, start);
    pe[4] = part < 65536 ? 0x04 : 0x06;
    chs(pe + 5, total - 1);
    put32(pe + 8, start);
    put32(pe + 12, part);
    s[510] = 0x55; s[511] = 0xAA;
    if (!rc && pwrite(fd, s, 512, 0) != 512) rc = -EIO;
    /* FAT16 boot sector */
    memset(s, 0, sizeof s);
    s[0] = 0xEB; s[1] = 0x3C; s[2] = 0x90;
    memcpy(s + 3, "MSDOS5.0", 8);
    put16(s + 11, 512);
    s[13] = (uint8_t)spc;
    put16(s + 14, rsv);
    s[16] = (uint8_t)nfat;
    put16(s + 17, rootent);
    if (part < 65536) put16(s + 19, part); else put32(s + 32, part);
    s[21] = 0xF8;
    put16(s + 22, fatsz);
    put16(s + 24, 63);
    put16(s + 26, 255);
    put32(s + 28, start);
    s[36] = 0x80;
    s[38] = 0x29;
    put32(s + 39, (uint32_t)time(NULL) ^ 0xE171u);
    memcpy(s + 43, "EL71CARD   ", 11);
    memcpy(s + 54, "FAT16   ", 8);
    s[510] = 0x55; s[511] = 0xAA;
    if (!rc && pwrite(fd, s, 512, (off_t)start * 512) != 512) rc = -EIO;
    /* both FATs: media + end-of-chain (clean) */
    memset(s, 0, sizeof s);
    s[0] = 0xF8; s[1] = 0xFF; s[2] = 0xFF; s[3] = 0xFF;
    for (uint32_t f = 0; f < nfat && !rc; f++)
        if (pwrite(fd, s, 512, (off_t)(start + rsv + f * fatsz) * 512) != 512) rc = -EIO;
    /* root directory: volume label */
    memset(s, 0, sizeof s);
    memcpy(s, "EL71CARD   ", 11);
    s[11] = 0x08;
    if (!rc && pwrite(fd, s, 512, (off_t)(start + rsv + nfat * fatsz) * 512) != 512) rc = -EIO;
    if (!rc && fsync(fd) < 0) rc = -errno;
    if (rc) { LOGE("mmc", "%s: write failed (%d)", path, rc); goto fail; }
    close(fd);
    LOGI("mmc", "%s: %u MB card, FAT16, %u clusters of %u KB%s", path, mb, clusters, spc / 2, e ? " (sparse)" : "");
    return 0;
fail:
    close(fd);
    unlink(path);
    return rc;
}

