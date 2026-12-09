/* dev/memtrim.c — periodic memory trimming on thread F (M2-T2, DESIGN §7).
 *  - SDRAM memfd: resident pages that are all zero are punched out (FALLOC_FL_PUNCH_HOLE).  This really frees
 *    shmem (the next access maps a fresh zero page, in every mapping: identity A8.. and the VM window AC..).
 *  - flash working copy (MAP_SHARED file, A0.. and the B0 alias): MADV_DONTNEED drops our page-table entries;
 *    the data stays in the page cache (clean pages are reclaimable by the kernel, dirty FFS pages are written
 *    back as usual), the idle working set faults back in (minor faults).  Lowers RssFile to the live set.
 * Period EL71_TRIM_S seconds (default 60, 0 = off); first pass 30 s after start.  Only thread F touches guest
 * memory, and this runs as an htimer callback on F between guest instructions, so nothing races. */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "dev.h"
#include "log.h"
#include "mem.h"
#include "timers.h"

#ifndef FALLOC_FL_KEEP_SIZE
#define FALLOC_FL_KEEP_SIZE 0x01
#endif
#ifndef FALLOC_FL_PUNCH_HOLE
#define FALLOC_FL_PUNCH_HOLE 0x02
#endif

static htimer_t *trim_timer;
static uint64_t passes, punched_total;
static unsigned char vec[SDRAM_SIZE / 0x1000];

static bool page_zero(const uint64_t *p)
{
    for (unsigned i = 0; i < 0x1000 / 8; i += 4)
        if (p[i] | p[i + 1] | p[i + 2] | p[i + 3]) return false;
    return true;
}

bool vdsp_in_call(void) __attribute__((weak));
static void trim(void *o)
{
    if (vdsp_in_call && vdsp_in_call()) return;   /* a 50 ms pass on thread F breaks the GSM L1 on a TCH (phone) */
    (void)o;
    uint64_t t0 = host_now_ns();
    unsigned resident = 0, punched = 0;
    if (mem_sdram_fd >= 0 && !mincore((void *)(uintptr_t)SDRAM_BASE, SDRAM_SIZE, vec)) {
        for (unsigned i = 0; i < SDRAM_SIZE / 0x1000; i++) {
            if (!(vec[i] & 1)) continue;
            resident++;
            if (!page_zero((const uint64_t *)(uintptr_t)(SDRAM_BASE + i * 0x1000u))) continue;
            if (fallocate(mem_sdram_fd, FALLOC_FL_PUNCH_HOLE | FALLOC_FL_KEEP_SIZE, (off_t)i * 0x1000, 0x1000)) {
                if (log_once(0x5452494D00000000ull | (unsigned)errno))
                    LOGW("trim", "fallocate(PUNCH_HOLE) on the SDRAM memfd: %s", strerror(errno));
                break;
            }
            punched++;
        }
    }
    if (mem_flash_len) {
        madvise((void *)(uintptr_t)FLASH_BASE, mem_flash_len, MADV_DONTNEED);
        madvise((void *)(uintptr_t)FLASH_ALIAS, mem_flash_len, MADV_DONTNEED);
    }
    struct stat st;
    long alloc_kb = mem_sdram_fd >= 0 && !fstat(mem_sdram_fd, &st) ? (long)st.st_blocks / 2 : -1;
    passes++;
    punched_total += punched;
    if (passes <= 3 || log_level >= LOG_DBG)
        LOGI("trim", "pass %llu: SDRAM %u resident pages, %u zero pages freed, memfd now %ld kB; flash PTEs dropped "
             "(%.1f ms)", (unsigned long long)passes, resident, punched, alloc_kb, (host_now_ns() - t0) / 1e6);
}

static int trim_init(void)
{
    const char *e = getenv("EL71_TRIM_S");
    int period = e ? atoi(e) : 60;
    if (period <= 0) return 0;
    trim_timer = htimer_new("memtrim", trim, NULL);
    htimer_periodic_at(trim_timer, host_now_ns() + 30000000000ull, (uint64_t)period * 1000000000ull);
    return 0;
}

static void trim_fini(void)
{
    struct stat st;
    if (passes && mem_sdram_fd >= 0 && !fstat(mem_sdram_fd, &st))
        LOGI("trim", "%llu passes, %llu zero SDRAM pages freed; SDRAM memfd %ld kB allocated at exit",
             (unsigned long long)passes, (unsigned long long)punched_total, (long)st.st_blocks / 2);
}

EL71_DEVICE(memtrim, .init = trim_init, .fini = trim_fini, .prio = 150);
