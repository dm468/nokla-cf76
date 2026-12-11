/* rtpatch.h — runtime firmware patches (VKP) chosen in the KaiOS app («Патчи»), applied at every start.
 *
 * WHERE.  $EL71_PATCHES (el71.sh: /data/local/el71n/patches): enabled.txt = one VKP file name per line, in apply order
 * (written by the app through el71.sh card patch on/off); the files are in vkp/; status.txt = result of the last
 * start (one line per enabled patch, read by the app).  No enabled.txt / no EL71_PATCHES = no runtime patches.
 *
 * HOW (rtp_startup, before mem_init, on the working copy FILE like the flash-mode safety scan):
 *  1. undo: <work>.rtpatch (journal of the last start: addr, bytes before, bytes written) — every range that still
 *     holds the written bytes gets its old bytes back; a range the firmware / flash mode changed since is left alone.
 *     So unticking a patch = it is gone at the next start; the working copy outside the journal is never touched.
 *  2. each enabled VKP in order: parse (full VKP syntax, vkp_parse), checks, apply in memory:
 *       area      every written byte in A0074000-A0077FFF (swilib table) or A0081000-A203FFFF (code, data,
 *                 resources, T9); boot core, EEPROM (EELITE/EEFULL), FFS, the SExit log: refused
 *       built in  the image already holds the patch's final bytes (vkp.list patch, fullflash had it): nothing to do
 *       old bytes each record: current bytes == old (placeholder bytes of old = any), or == new; a record without
 *                 old data needs FF bytes (free space) unless it is already new; first mismatch -> the whole patch
 *                 is skipped
 *       el71-native  a changed byte inside an mkimage edit (HLE entry, udf trap site, MMIO alias, base VKP with
 *                 other bytes) or inside an HLE'd function body (img/native-ranges.tsv) -> skipped
 *       patch N   a written byte overlaps a patch applied earlier in this start -> skipped
 *  3. instruction census of the changed bytes (+-16 bytes context, heuristics of flashview.c / mkimage): svc 0 ->
 *     nop, other svc / mrs / msr cpsr_c / cp15 / ldm^ -> udf, registered in the trap table (rtp_register_sites).
 *  4. journal written (fsync, rename) BEFORE the bytes; then only the bytes that differ are pwrite'n.  Patched bytes
 *     are not marked dirty in .meta: an image rebuild drops them (and the next start applies them again).
 * The flash mode undoes the journal first (rtp_startup with apply=false): V_Klay sees the image without them. */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdio.h>

/* ---- VKP parser (tests: tests/test_rtpatch.c; spec: @sie-js/vkp docs/vkp_file_format.txt) ---- */
typedef struct {
    uint32_t addr;              /* absolute flash address (A0000000..) */
    uint32_t nnew, nold;        /* nold 0 = no old data */
    uint8_t *nw, *old, *omask;  /* omask[i] 0 = placeholder byte in old (not checked) */
    int line;
} vkp_rec_t;
typedef struct {
    vkp_rec_t *r;
    unsigned n, cap;
    unsigned ph_new;            /* placeholders in new data (patch needs editing: refused) */
    char err[200];
} vkp_t;
int  vkp_parse(const char *text, size_t len, vkp_t *v);     /* 0 ok, -1 error (v->err) */
void vkp_free(vkp_t *v);

/* ---- runtime patches ---- */
/* work = working copy (flash_work_path), patches_bin = mkimage edit list, image = image path (native-ranges.tsv next
 * to it).  apply=false: undo only (flash mode). */
void rtp_startup(const char *work, const char *patches_bin, const char *image, bool apply);
void rtp_register_sites(void);
/* dry run for the app (el71run --rtpatch-check NAMES): enabled.txt (or NAMES, comma-separated, '-' = enabled.txt)
 * checked against the working copy / image without writing anything; status lines on stdout.  Returns 0. */
int  rtp_check(const char *work, const char *patches_bin, const char *image, const char *names);

/* core for tests: run on an in-memory flash image (FLASH_SIZE bytes at `img`), journal ignored.  names: list of
 * VKP files (absolute paths), status lines to `out`.  Returns number of applied patches; `img` is modified. */
int  rtp_run_mem(uint8_t *img, const char *const *paths, unsigned n, FILE *out);
unsigned rtp_nsites(void);
