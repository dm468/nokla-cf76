/* mmc.h — EL71 memory card (microSD/TransFlash, drive 4:\) = one raw disk image file on the host (dev/mmc.c).
 *
 *   MMCI F7300000  CLC/ID wrapper
 *   MCI  F7301000  ARM PL180, IRQ 148, data only by DMA (DMAC request lines 6 and 13, SCU_DMARS select 1) or FIFO
 *   card           SD v2: standard capacity (SDSC, CSD v1, byte addresses) up to 2 GB; above 2 GB high capacity
 *                  (SDHC: OCR CCS after ACMD41 with HCS, CSD v2.0, block addresses) up to 32 GB.  SDHC needs the
 *                  firmware patch "SDHC memory card support" (patches/sdhc15_EL71v45.vkp); without it (no HCS) the
 *                  card stays busy, as a real one, and 4:\ is empty
 *
 * Driver behaviour (EL71v45, pmb887x-emu-web doc/sd-card-probe.md + sd-card.md): CMD0, CMD8, CMD55+ACMD41 loop,
 * CMD2, CMD3, CMD9, CMD13, CMD7, CMD16, CMD17/18 (+CMD12), CMD24/25 (+CMD12); DATACTRL written before the command for
 * reads, after the response for writes; MASK0 = 0x45 (response) for data commands, the firmware then waits for the
 * DMA TC as well.  No card-detect interrupt on HW id 0x28: card presence = "the card answers at the boot scan".
 *
 * --mmc may also name a raw block device (the Nokia's microSD, /dev/block/mmcblk1): opened O_EXCL (refused while
 * mounted; KaiOS cannot mount it meanwhile) + O_DIRECT, size by BLKGETSIZE64 (<= 32 GB), whole-sector I/O only; an I/O
 * error (card pulled out) empties the slot instead of failing.
 *
 * The image is never read into RAM: pread/pwrite per transfer (<= 64 KB, DATALENGTH is 16 bit), fdatasync 2 s after
 * the last write and at exit.  Without --mmc the slot is empty (every command with response times out). */
#pragma once
#include "el71.h"

extern const char *mmc_opt_path;      /* --mmc FILE: card image (raw disk: MBR + FAT16/FAT32), opened read/write */

/* Create PATH as a formatted card of MB megabytes (MBR + one partition at 1 MiB, label EL71CARD: FAT16 up to 2048 MB,
 * FAT32 above (SDHC)); space is
 * reserved with fallocate (sparse if the file system cannot).  Refuses an existing file unless force.
 * Returns 0 or -errno (message logged). */
int mmc_format(const char *path, unsigned mb, int force);
#define MMC_MIN_MB 16
#define MMC_SDSC_MB 2048               /* SDSC up to here: CSD v1 with READ_BL_LEN 10 */
#define MMC_MAX_MB 32768               /* SDHC: CSD v2.0, C_SIZE 16 bits used (SDXC above is not modelled) */

/* statistics (tests, exit log) */
typedef struct mmc_stats {
    uint64_t cmds, blocks_read, blocks_written, bytes_read, bytes_written, errors;
} mmc_stats_t;
const mmc_stats_t *mmc_get_stats(void);
bool mmc_card_present(void);
int mmc_card_kind(void);
/* raw card only: flush + close the device (PATH = its path) / open it again (-errno: the slot stays empty) */
int mmc_suspend(char *path, unsigned n);
int mmc_resume(void);            /* 0 no card, 1 image file, 2 raw block device (the Nokia's microSD) */
/* tests: insert (path) or remove (NULL) the card before the firmware scans */
int mmc_attach(const char *path);


/* the FAT partition of a raw disk (image file or block device): first MBR entry, or the whole disk when sector 0 is a
 * FAT boot sector (rsvc_ovl.c); a loop device over DEV at OFF (node made in /dev, LO_FLAGS_AUTOCLEAR).  0 or -errno */
int mmc_part_find(const char *dev, uint64_t *off, uint64_t *size);
int mmc_loop_attach(const char *dev, uint64_t off, uint64_t size, char *node, unsigned n, int *lfd_out);
/* drive 4:\ as Linux files (mmc_fs.h): true while the card's blocks belong to the kernel's vfat, not the firmware */
bool mmc_fs_mode(void);
