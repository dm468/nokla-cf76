/* mmc_fs.h — drive 4:\ as Linux files (dev/mmc_fs.c): the MMC file system process's dispatcher in C.
 *
 * EL71_MMC_FS=1 (el71.conf; default see mmc_fs.c): every file operation of the firmware on 4:\ (the MMC FS process
 * 0x4100, dispatcher FUN_a04da284, operations 0x00..0x20) runs on a Linux directory instead of the firmware's FAT
 * library: the card's FAT partition mounted by the kernel's vfat (raw microSD or image, mounted in a private mount
 * namespace of a helper child, see mmc_fs.c), or a plain host directory (--mmc DIR, PC tests).  The firmware's FAT
 * library never mounts the card then (its mount/unmount are HLE'd to no-ops), and the card driver's block I/O is
 * refused, so the same blocks are never cached twice.  EL71_MMC_FS=0: emergency fallback - the firmware's own FAT library over the plain card model (dev/mmc.c, MCI/DMA
 * emulation, no HLE; slow). */
#pragma once
#include "el71.h"

/* called by mmc_attach(): PATH is a directory (always FS mode), a block device or an image.  0 = FS mode on (root
 * ready), <0 = not used (the caller attaches the card block-level). */
int  mmc_fs_start(const char *path, int is_dir, int is_blk);
bool mmc_fs_active(void);
int  mmc_fs_rootfd(void);             /* O_PATH fd of the card's root folder, -1 when not in FS mode */
void mmc_fs_stop(void);               /* close everything, sync, unmount (exit) */
const char *mmc_fs_desc(void);

/* tests: use host directory DIR as 4:\ without a card model; NULL = detach */
int  mmc_fs_test_attach(const char *dir);
/* tests: run dispatcher operation OP with the payload at guest address MSG_PAYLOAD (cookie first), reply at REPLY
 * (12 bytes: cookie, u16 err, value).  Returns 1 handled, 0 = left to the native dispatcher. */
int  mmc_fs_test_op(unsigned op, uint32_t payload, uint32_t reply);
/* free-space bytes -> the firmware's u32 (saturates at 0x7FFFFFFF; PATCH = SDHC v1.5: 16-byte units above 2 GB, *BIG) */
uint32_t mmc_fs_free_value(uint64_t bytes, bool patch, bool *big);
