/* flashview.h — flash mode ("Режим прошивки", src/bootmode.c) on top of the working copy, and the code-patch safety
 * scan at the next normal start (DESIGN: native execution needs every svc/msr/mrs/cp15 neutralised, mkimage did that
 * for the image; code written later by siepatcher/V_Klay is handled here).
 *
 * ORIGINAL VIEW.  The working copy holds the image as mkimage patched it (svc/msr/mrs/cp15 -> udf, HLE stubs, MMIO
 * aliases, netfw VKP; patches.bin lists every edit with its old and new bytes) plus the firmware's own EEPROM/FFS
 * writes.  The flash mode shows the host tool the ORIGINAL bytes: where the working copy still holds an edit's new
 * bytes the old ones are returned (same for the sites added by the safety scan, <work>.usersites).  So a fullflash
 * read is a normal EL71 fullflash, VKP "old" data matches and siepatcher/V_Klay reverts work.
 * WRITES (Chaos 'F': erase the 256 KB block, program the bytes) are translated back: where the new data equals an
 * edit's old bytes, the edit's new bytes are stored (runner patches stay); everything else is stored as written.
 * Blocks that change are marked dirty in <work>.meta (survive an image rebuild) and the changed byte ranges are
 * appended to <work>.flashlog.
 *
 * SAFETY SCAN (fv_startup, every normal start, before the guest runs): if <work>.flashlog exists, the ranges in it
 * (+-16 bytes) are scanned with the window heuristic of tools/mkimage.py heuristic_scan / research/B-scan.py:
 *   ARM words (cond != F, >= 2 of the 4 neighbour words with cond AL; conditional ones need 3) classified as in
 *   mkimage classify_arm: svc, mrs/msr CPSR (control fields), mrs/msr SPSR, ldm/stm ^, <op>s pc, mcr/mrc p14/p15;
 *   Thumb svc (DFxx) not inside ARM code, not the 2nd half of a BL, with code-like neighbours.
 * Every finding is replaced like mkimage does (svc 0 -> nop; other svc -> udf with the svc number, kind SVC_SEXIT /
 * SVC_4 / SVC_SWI, Thumb svc 0xC7 + 16-bit number = EXT; the others -> udf kind MRS/MSR/EXC/CP) and appended to
 * <work>.usersites, which every start loads into the trap-site table (trap_add_sites) next to patches.bin.
 * Report: <work>.patchscan.txt.  EL71_PATCHSCAN=0 skips the scan (flashlog kept).  A finding that cannot be handled
 * (address outside the flash image) stops the start with a clear message. */
#pragma once
#include <stdio.h>
#include "el71.h"
#include "trap.h"

int  fv_load(const char *patches_bin, const char *work);    /* edits + usersites; 0 ok, -1 error */
void fv_read(int fd, uint32_t off, uint8_t *buf, uint32_t len);   /* original view of [off, off+len) */
/* Chaos 'F': erase the block of `off`, program data[0..len) at off (in one block).  Returns 0 or -1 (I/O). */
int  fv_program(int fd, uint32_t off, const uint8_t *data, uint32_t len);
unsigned fv_nedits(void);
unsigned fv_nusersites(void);

/* normal start: before mem_init (edits the working copy file) / after trap_load_sites (registers the sites) */
void fv_startup(const char *work, const char *patches_bin);
void fv_register_sites(void);

/* runtime patches (rtpatch.h): the safety scan over bytes in memory (buf = [buf_lo, buf_hi)), findings in [lo, hi)
 * +-16 bytes; mkimage edit at a flash address (1 + its old / new byte and kind, 0 none; needs fv_load) */
unsigned fv_scan_mem(const uint8_t *buf, uint32_t buf_lo, uint32_t buf_hi, uint32_t lo, uint32_t hi, FILE *rep,
                     trap_site_t *out, unsigned max);
int  fv_edit_at(uint32_t a, uint8_t *oldb, uint8_t *newb, unsigned *kind);

/* scanner core (tests): classify one ARM word like mkimage classify_arm: 0 none, -1 svc, else site kind */
int  fv_classify_arm(uint32_t w);
