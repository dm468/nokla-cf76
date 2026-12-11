/* crashdump.h — memory dump of the guest at a crash (src/crashdump.c), next to the crash report.
 *
 * File: <report dir>/crash-YYYYMMDD-HHMMSS.ram.gz = gzip (RFC 1952, our own deflate encoder: no zlib in the static
 * runner) of one stream:
 *     "EL71RAM 1\n"
 *     "key: value\n" ...          metadata: time, reason, pc/lr/task, r0..r15 cpsr, CP15, runner/image md5, paths
 *     "run NAME BASE SIZE OFFSET\n" ...   one line per contiguous range of dumped pages (hex; OFFSET = byte offset of
 *                                      its data in this uncompressed stream)
 *     "end\n", zero padding up to the first OFFSET (4 KB aligned)
 *     data of the runs, in order.
 * Pages that cannot be read (unmapped VM window, PROT_NONE) or are all zero are left out: a gap between runs = not
 * dumped (all zero or unmapped).  Regions: ITCM/DTCM (from the shadow buffers when the host cannot map them), SRAM
 * 00080000, SDRAM A8000000, the A9000000 pages, the firmware VM window AC000000..AD7FFFFF as the guest sees it
 * (= the firmware heap), the ext heap windows (EL71_EXTHEAP_MB), the runner's host page 0F020000.
 * PC side: tools/el71dump.py (info / extract a region / ELF core for Ghidra or gdb).
 *
 * EL71_CRASH_DUMPS=N: keep the newest N dumps (default 2; 0 = no dump).  The dump is written by a background thread
 * while the crash screen runs (the guest is stopped; the screen shows "Saving memory dump... N%" / "Dump saved: ...");
 * after Restart / Exit / the screen timeout the runner waits for it (EL71_CRASH_DUMP_WAIT_S, default 120 s), then
 * stops it where it is: the file is then a valid gzip whose data ends early ("partial", el71dump.py says which runs
 * are cut).  Order: ITCM/DTCM, SRAM, SDRAM, A9, host page, VM window, ext heap.  Skipped with a log line when the file
 * system has less than 64 MB free.  A crash-*.ram.gz.part left by a killed runner is a truncated gzip (el71dump.py
 * reads it too).  Test: EL71_CRASH_DUMP_SLOW_MS=N pauses N ms per MB written. */
#pragma once
#include "el71.h"
#include <stdio.h>

/* one memory source of a dump: [base, base+size) read through `read` (NULL = plain guest address, checked with
 * mem_readable per page) */
typedef struct cd_region {
    const char *name;
    uint32_t base, size;
    const uint8_t *host;        /* non-NULL: the bytes are here (e.g. the ITCM shadow buffer) */
} cd_region_t;

/* write a dump of `regions` with metadata text `meta` (lines "key: value\n") to fd; returns 0 or -errno.
 * *raw_bytes / *gz_bytes (optional) = uncompressed / compressed size */
int crashdump_write_fd(int fd, const cd_region_t *regions, int n, const char *meta, uint64_t *raw_bytes,
                       uint64_t *gz_bytes);

/* crash.c: start the dump for report base path (".../crash-YYYYMMDD-HHMMSS"); background = own thread */
void crashdump_start(const char *base, bool background);
/* crash.c: wait for a background dump (max_ms; tick() called every 50 ms, may be NULL), then stop it early (partial
 * dump, <= 10 s more).  false = still running */
bool crashdump_wait(int max_ms, void (*tick)(void));
enum { CD_NONE, CD_RUNNING, CD_SAVED, CD_PARTIAL, CD_FAILED, CD_SKIPPED };
/* state CD_* and a one-line text for the crash screen ("" for CD_NONE) */
int crashdump_status(char *buf, size_t n);

/* tests: stop crashdump_write_fd early (as crashdump_wait does at its time limit); did the last one stop early? */
void crashdump_set_abort(int on);
int  crashdump_was_partial(void);

/* gzip encoder (exposed for tests) */
typedef struct gz_enc gz_enc_t;
gz_enc_t *gz_open(int fd);
int  gz_put(gz_enc_t *g, const void *p, size_t n);     /* 0 or -errno */
int  gz_close(gz_enc_t *g, uint64_t *out_bytes);       /* flush, trailer, free; 0 or -errno */
uint32_t cd_crc32(uint32_t crc, const void *p, size_t n);
/* md5 of a file as 32 hex chars ("?" on error) */
void cd_md5_file(const char *path, char out[33]);
