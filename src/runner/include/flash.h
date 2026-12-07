/* flash.h — NOR flash ST M18 0020:8819 (64 MB, 8 partitions x 8 MB, 256 KB blocks) behind EBU CS0 (M1-T7,
 * DESIGN §5 "flash (CFI)").  Port of pmb887x-emu qemu/hw/arm/pmb887x/flash.c (GPL-2.0) onto the native layout.
 *
 * Memory: mem.c maps the WORKING COPY of the image MAP_SHARED at A0000000 (R+X) and B0000000 (R).  Reads in
 * read-array mode never trap.  Any write to A0/B0 faults (mapping is read-only) -> decoder -> this model (it is
 * registered as an MMIO region over both windows).  When a partition (8 MB) leaves read-array mode (ID/CFI
 * query, status, program/erase in progress) its pages at A0 and B0 become PROT_NONE, so reads trap and return
 * status/ID/CFI/OTP words; on 0xFF (or any path back to read-array) the pages get their normal protection back.
 * Pages the shadow MMU has remapped (RAM page over a flash page, A06249D4) are never touched.
 * Program/erase = pread/pwrite on the working copy (immediately visible in both mappings).
 * Execution from a partition that is not in read-array mode (would crash on the real chip without cache):
 * WARN once per pc, the 4 KB page is made R+X again ("exec window") and execution continues.
 *
 * Working copy (flash_prepare_image, called by main.c before mem_init):
 *   default <image>.work next to the image (--flash-work FILE to choose), created by copying the image when
 *   missing or with --flash-reset.  <work>.meta records the base image stamp (size + mtime) and a bitmap of the
 *   256 erase blocks the firmware has programmed/erased.  If the base image changed (mkimage rebuilt it), the
 *   working copy is rebuilt from the new base and the dirty blocks (EEPROM/FFS written by the firmware) are
 *   carried over.  <work>.efa keeps the 32 KB extended flash array.
 * OTP (protection registers, query index 0x80 / 0x89): built from ESN/IMEI of a pmb887x-emu .esn file
 *   (KEY="VALUE" lines: ESN, IMEI) like `pmb887x-emu --siemens-esn/--siemens-imei`.  --esn FILE, default
 *   <image>.esn, then <image dir>/../../fwsrc/emu/el71-23oct-noelfpack.bin.esn.  Without it the emulator's
 *   default IMEI is used and the firmware stops with SExit 0x202 (IMEI check A0D5D514).
 *   The ESN/IMEI are the user's: never log them, never publish the image or the working copy. */
#pragma once
#include "el71.h"

/* options (main.c) */
extern const char *flash_opt_work;    /* --flash-work FILE */
extern const char *flash_opt_esn;     /* --esn FILE */
extern int flash_opt_reset;           /* --flash-reset */

/* Prepare the working copy for base image `image`; returns the path mem_init() must map.  Dies on I/O errors. */
const char *flash_prepare_image(const char *image);
void flash_workcopy_close(void);      /* forget the working-copy bookkeeping (tests) */

/* Default protection of a flash page at A0.. for the shadow MMU when it returns a page to identity
 * (PROT_NONE while the partition is out of read-array mode). */
int flash_page_prot(uint32_t va);

/* ---- model core (also used by unit tests on a scratch file at other addresses) ---- */
#define FLASH_NBANKS     8
#define FLASH_BANK_SIZE  0x00800000u
#define FLASH_BLOCK_SIZE 0x00040000u
#define FLASH_NBLOCKS    (FLASH_SIZE / FLASH_BLOCK_SIZE)
#define FLASH_EFA_SIZE   0x8000u
#define FLASH_EFA_BLOCK  0x2000u

typedef struct flash_stats {
    uint64_t cmds, programs, prog_bytes, erases, buffered, queries, status_reads, lock_cmds, errors, exec_windows,
             prot_switches, aborts, lazy_opens, lazy_pages, hle_calls, hle_patches;
    uint64_t ns_prot, ns_io;          /* host ns spent in mprotect / in program+erase file I/O */
} flash_stats_t;

/* Attach the model: a_base/b_base = cached / uncached windows (A0000000 / B0000000 in the runner), len = mapped
 * bytes (multiple of 8 MB not required), fd = read-write fd of the file mapped there (-1 = read-only: programs
 * and erases are refused with a logged error).  Registers the MMIO regions and the exec fault hook. */
int  flash_attach(uint32_t a_base, uint32_t b_base, uint32_t len, int fd);
void flash_detach(void);
void flash_set_otp(const char *esn_hex8, const char *imei15);   /* NULL = emulator defaults */
void flash_get_stats(flash_stats_t *s);
bool flash_bank_in_array(unsigned bank);
const uint8_t *flash_dirty_map(void);   /* FLASH_NBLOCKS bits */
/* With the MMU on, a partition back in read-array mode keeps B0 PROT_NONE until the guest reads B0 (lazy, saves two
 * 8 MB mprotects per program/erase); this makes every such partition readable now (host code reading B0 directly). */
void flash_settle(void);

/* host-side access for the flash mode (src/bootmode.c, src/flashview.c), after flash_prepare_image():
 * working-copy path; blocks written by the host (marked dirty in <work>.meta so a rebuild from a new base keeps
 * them); OTP0 protection register words (ESN) as the chip returns them (query index 0x80..). */
const char *flash_work_path(void);
void flash_host_written(uint32_t off, uint32_t len);
void flash_host_otp0(uint16_t *otp0, unsigned n);
