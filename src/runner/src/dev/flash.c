/* dev/flash.c — NOR flash ST M18 0020:8819 CFI command automaton + working copy + OTP (flash.h, M1-T7).
 * Command set ported from pmb887x-emu qemu/hw/arm/pmb887x/flash.c (GPL-2.0), CFI/PRI tables and geometry from
 * its gen/flash-info.c (0020:8819), OTP encoding from src/siemens/otp.cpp. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <ctype.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include "flash.h"
#include "dev.h"
#include "mem.h"
#include "trap.h"
#include "decode.h"
#include "mmu.h"
#include "timers.h"
#include "log.h"
#include "hle.h"

const char *flash_opt_work;
const char *flash_opt_esn;
int flash_opt_reset;

int mmu_host_prot(uint32_t addr) __attribute__((weak));

/* ---------------- chip description (gen/flash-info.c, 0020:8819) ---------------- */
#define VID 0x0020
#define PID 0x8819
#define CFG_CR 0xF907
#define CFG_EHCR 0x0004
#define CFI_ADDR 0x10
#define CFI_INDEX_MASK 0xFFF
#define PRI_ADDR 0x10A
#define OTP0_ADDR 0x80
#define OTP0_SIZE 0x12
#define OTP0_FACTORY 0x8
#define OTP1_ADDR 0x89
#define OTP1_SIZE 0x102
#define BUF_MAX 512                       /* CFI: max buffer 2^0x0A bytes = 512 words */

static const uint8_t cfi_tab[] = {
    0x51, 0x52, 0x59, 0x00, 0x02, 0x0A, 0x01, 0x00, 0x00, 0x00, 0x00, 0x17, 0x20, 0x85, 0x95, 0x06,
    0x0B, 0x0A, 0x00, 0x02, 0x02, 0x02, 0x00, 0x1A, 0x01, 0x00, 0x0A, 0x00, 0x01, 0xFF, 0x00, 0x00,
    0x04,
};
static const uint8_t pri_tab[] = {
    0x50, 0x52, 0x49, 0x31, 0x34, 0xE6, 0x07, 0x00, 0x00, 0x01, 0x33, 0x00, 0x18, 0x90, 0x02, 0x80,
    0x00, 0x03, 0x03, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x04, 0x05, 0x03, 0x02,
    0x03, 0x07, 0x01, 0x16, 0x00, 0x08, 0x00, 0x11, 0x00, 0x00, 0x01, 0x1F, 0x00, 0x00, 0x04, 0x64,
    0x00, 0x12, 0x03, 0x0A, 0x00, 0x10, 0x00, 0x10, 0x00, 0x01, 0x16, 0x00, 0x01, 0x00, 0x11, 0x00,
    0x00, 0x01, 0x03, 0x00, 0x20, 0x00, 0x64, 0x00, 0x01, 0x03, 0x00, 0x80, 0x00, 0x00, 0x00, 0x80,
};

#define ST_LOCKED   (1u << 1)
#define ST_PROG_ERR (1u << 4)
#define ST_ERASE_ERR (1u << 5)
#define ST_READY    (1u << 7)
#define ST_ERRORS   ((1u << 1) | (1u << 3) | (1u << 4) | (1u << 5) | (1u << 8) | (1u << 9))
#define ST_SEQ_ERR  (ST_PROG_ERR | ST_ERASE_ERR)

typedef struct fbuf { uint32_t off; uint16_t val; } fbuf_t;
typedef struct bank {
    unsigned n;
    uint32_t off;                 /* flash offset of the partition */
    uint8_t cmd, wcycle;
    uint32_t cmd_addr;            /* flash offset of the cycle-0 write */
    uint16_t status;
    bool a_none, b_none;          /* A0 / B0 pages are PROT_NONE (not in read-array mode, or B0 lazily, see below) */
    uint32_t buf_size, buf_index;
    uint32_t open_pg[32], n_open; /* lazy B0: pages opened one by one while the rest of B0 stays PROT_NONE */
    uint32_t buf_next;            /* buffered program: every entry so far is below this offset (append fast path) */
    fbuf_t buf[BUF_MAX];
} bank_t;

static struct {
    bool attached;
    uint32_t a, b, len;
    int fd;
    bank_t bank[FLASH_NBANKS];
    bool locked[FLASH_NBLOCKS], locked_down[FLASH_NBLOCKS];
    uint8_t efa[FLASH_EFA_SIZE];
    bool efa_locked[FLASH_EFA_SIZE / FLASH_EFA_BLOCK], efa_locked_down[FLASH_EFA_SIZE / FLASH_EFA_BLOCK];
    uint16_t otp0[OTP0_SIZE / 2], otp1[OTP1_SIZE / 2];
    uint8_t dirty[FLASH_NBLOCKS / 8];
    flash_stats_t st;
    uint64_t t_start, t_last;         /* host_now_ns() at attach / at the last trapped chip access */
} F;

/* working copy bookkeeping (flash_prepare_image) */
static char *work_path, *meta_path, *efa_path, *base_path;
static struct stat base_st;

static void meta_save(void);

/* host time spent in mprotect / file I/O (stats only; real clock even with --vtime) */
static uint64_t clk_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000u + ts.tv_nsec;
}

/* ---------------- protection switching ---------------- */
static bool is_override(uint32_t va) { return F.a == FLASH_BASE && mmu_host_prot && mmu_host_prot(va) >= 0; }

static void prot_a(uint32_t va, uint32_t size, int prot)
{
    uint32_t start = va, end = va + size;
    for (uint32_t pg = va; pg <= end; pg += 0x1000) {
        bool stop = pg == end || is_override(pg);
        if (stop) {
            if (pg > start && mprotect((void *)(uintptr_t)start, pg - start, prot))
                die("flash: mprotect %08x+%x: %s", start, pg - start, strerror(errno));
            start = pg + 0x1000;
        }
    }
}

static const char *a_names[FLASH_NBANKS] = { "flash0", "flash1", "flash2", "flash3", "flash4", "flash5", "flash6", "flash7" };
static const char *b_names[FLASH_NBANKS] = { "flash-b0-0", "flash-b0-1", "flash-b0-2", "flash-b0-3",
                                             "flash-b0-4", "flash-b0-5", "flash-b0-6", "flash-b0-7" };

/* A0 is the CACHED view: once the MMU (and with it the caches) is on, the firmware's flash driver talks to the
 * chip only through the uncached alias B0 (A07FEC4C), and code/data reads through A0 while a partition is busy
 * are cache hits on the real phone (e.g. the OS tick hook A04D2008 in partition 0 during a CFI query).  So with
 * SCTLR.M=1 only B0 leaves read-array mode; A0 keeps returning array data.  With the MMU off (boot core, early
 * reset code probes the chip at A0000AAA) both windows follow the chip. */
/* Lazy B0: a program/erase is command -> (data) -> status polls -> 0xFF, and the FFS issues the next one right away;
 * flipping 8 MB of B0 between PROT_NONE and PROT_READ twice per operation was most of the cost of a flash write
 * (mprotect of a populated 8 MB range: ~80 us each on the phone, 50 000 per 300 KB download).  So with the MMU on
 * (A0 = cached view, untouched) a partition that returns to read-array mode keeps B0 PROT_NONE; a guest read of B0
 * then traps (it would trap anyway), bank_open_page() makes just that 4 KB page readable and the read returns array
 * data (array_read).  The next command re-protects only the opened pages.  After 32 pages the whole partition is
 * opened (one big mprotect, as before).  In command mode every page of the partition is PROT_NONE, as before, so
 * the firmware sees exactly the same values; only which/when mprotects happen changes.  The mem.c region of a
 * lazily protected B0 stays "PROT_NONE" (opened pages = false negatives of mem_readable: host code takes the slow,
 * correct path).  flash_settle() opens all such partitions (detach, tests). */
static void bank_set_b(bank_t *p, bool none)
{
    uint32_t size = F.len - p->off < FLASH_BANK_SIZE ? F.len - p->off : FLASH_BANK_SIZE;
    int pb = none ? PROT_NONE : PROT_READ;
    uint64_t t0 = clk_ns();
    if (mprotect((void *)(uintptr_t)(F.b + p->off), size, pb)) die("flash: mprotect B %08x: %s", F.b + p->off, strerror(errno));
    F.st.ns_prot += clk_ns() - t0;
    mem_note(F.b + p->off, size, pb, b_names[p->n]);
    p->b_none = none;
    p->n_open = 0;
}

static void page_prot(uint32_t va, int prot)
{
    uint64_t t0 = clk_ns();
    if (mprotect((void *)(uintptr_t)va, 0x1000, prot)) die("flash: mprotect B page %08x: %s", va, strerror(errno));
    F.st.ns_prot += clk_ns() - t0;
}

static void bank_open_b(bank_t *p)
{
    if (p->cmd || !p->b_none || p->off >= F.len) return;
    bank_set_b(p, false);
    F.st.prot_switches++;
    F.st.lazy_opens++;
    LOGT("flash", "bank %u B0 readable again (array read) pc=%08x", p->n, bus_cur_pc);
}

static void bank_open_page(bank_t *p, uint32_t off)
{
    if (p->n_open == ARRAY_SIZE(p->open_pg)) { bank_open_b(p); return; }
    uint32_t va = (F.b + off) & ~0xFFFu;
    page_prot(va, PROT_READ);
    p->open_pg[p->n_open++] = va;
    F.st.lazy_pages++;
}

static void bank_close_pages(bank_t *p)
{
    for (uint32_t i = 0; i < p->n_open; i++) page_prot(p->open_pg[i], PROT_NONE);
    p->n_open = 0;
}

void flash_settle(void)
{
    if (!F.attached) return;
    for (unsigned i = 0; i < FLASH_NBANKS; i++) bank_open_b(&F.bank[i]);
}

static void bank_apply_prot(bank_t *p)
{
    bool want_b = p->cmd != 0, want_a = want_b && !(cp15.sctlr & SCTLR_M);
    if (!want_b && p->b_none && !p->a_none && !want_a && (cp15.sctlr & SCTLR_M)) want_b = true;   /* lazy B0 */
    if (p->cmd && p->n_open) bank_close_pages(p);
    if ((want_a == p->a_none && want_b == p->b_none) || p->off >= F.len) return;
    uint32_t size = F.len - p->off < FLASH_BANK_SIZE ? F.len - p->off : FLASH_BANK_SIZE;
    if (want_a != p->a_none) {
        int pa = want_a ? PROT_NONE : PROT_READ | PROT_EXEC;
        uint64_t t0 = clk_ns();
        prot_a(F.a + p->off, size, pa);
        F.st.ns_prot += clk_ns() - t0;
        mem_note(F.a + p->off, size, pa, a_names[p->n]);
        p->a_none = want_a;
    }
    if (want_b != p->b_none) bank_set_b(p, want_b);
    F.st.prot_switches++;
    LOGT("flash", "bank %u -> %s (cmd %02x)%s pc=%08x", p->n, want_b ? "command mode" : "read array", p->cmd,
         want_b && !want_a ? " [A0 stays cached view]" : "", bus_cur_pc);
}

int flash_page_prot(uint32_t va)
{
    if (F.attached && va - F.a < F.len && F.bank[(va - F.a) / FLASH_BANK_SIZE].a_none) return PROT_NONE;
    return PROT_READ | PROT_EXEC;
}

bool flash_bank_in_array(unsigned n) { return n < FLASH_NBANKS && F.bank[n].cmd == 0; }
const uint8_t *flash_dirty_map(void) { return F.dirty; }
void flash_get_stats(flash_stats_t *s) { *s = F.st; }

/* ---------------- storage ---------------- */
static void err(bank_t *p, const char *fmt, ...) PRINTF(2, 3);
static void err(bank_t *p, const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    F.st.errors++;
    if (log_once(0x464C534800000000ull ^ ((uint64_t)bus_cur_pc << 8) ^ (uint64_t)strlen(buf) ^ ((uint64_t)p->cmd << 40)))
        LOGE("flash", "<%u> %s (pc=%08x)", p->n, buf, bus_cur_pc);
}

static void mark_dirty(uint32_t off, uint32_t size)
{
    bool changed = false;
    for (uint32_t b = off / FLASH_BLOCK_SIZE; b <= (off + size - 1) / FLASH_BLOCK_SIZE && b < FLASH_NBLOCKS; b++)
        if (!(F.dirty[b >> 3] & (1u << (b & 7)))) { F.dirty[b >> 3] |= 1u << (b & 7); changed = true; }
    if (changed) meta_save();
}

static uint32_t array_read(uint32_t off, unsigned size)
{
    uint32_t v = 0;
    if (off + size > F.len) return size == 4 ? 0xFFFFFFFFu : (1u << (size * 8)) - 1;
    const bank_t *p = &F.bank[off / FLASH_BANK_SIZE];
    if (!p->b_none) {                                            /* B window is readable: plain load */
        memcpy(&v, (void *)(uintptr_t)(F.b + off), size);
        return v;
    }
    if (!p->a_none && !is_override(F.a + off) && (off & 0xFFF) + size <= 0x1000) {   /* same file, A0 view */
        memcpy(&v, (void *)(uintptr_t)(F.a + off), size);
        return v;
    }
    int fd = F.fd >= 0 ? F.fd : mem_flash_fd;
    if (pread(fd, &v, size, off) != (ssize_t)size) LOGE("flash", "pread %08x: %s", off, strerror(errno));
    return v;
}

static void data_write(bank_t *p, uint32_t off, uint32_t value, unsigned size)
{
    if (F.fd < 0) { err(p, "program %08x: flash is read-only (no working copy)", F.a + off); return; }
    if (off + size > F.len) { err(p, "program %08x beyond image", F.a + off); return; }
    uint8_t d[4];
    uint64_t t0 = clk_ns();
    if (pread(F.fd, d, size, off) != (ssize_t)size) die("flash: pread %08x: %s", off, strerror(errno));
    for (unsigned i = 0; i < size; i++) d[i] &= value >> (8 * i);
    if (pwrite(F.fd, d, size, off) != (ssize_t)size) die("flash: pwrite %08x: %s", off, strerror(errno));
    F.st.prog_bytes += size;
    mark_dirty(off, size);
    F.st.ns_io += clk_ns() - t0;
}

static unsigned block_of(uint32_t off) { return off / FLASH_BLOCK_SIZE; }

/* ---------------- EFA / OTP ---------------- */
static void efa_save(uint32_t off, uint32_t size)
{
    if (!efa_path) return;
    int fd = open(efa_path, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) { LOGE("flash", "%s: %s", efa_path, strerror(errno)); return; }
    struct stat st;
    if (!fstat(fd, &st) && st.st_size != FLASH_EFA_SIZE) { off = 0; size = FLASH_EFA_SIZE; }
    if (pwrite(fd, F.efa + off, size, off) != (ssize_t)size) LOGE("flash", "%s: %s", efa_path, strerror(errno));
    close(fd);
}

static int efa_block(bank_t *p, uint32_t off)
{
    uint32_t eo = off - p->off;
    if (eo >= FLASH_EFA_SIZE) { err(p, "[EFA] unknown addr %08x", F.a + off); return -1; }
    return eo / FLASH_EFA_BLOCK;
}

static void hex_fill(uint8_t *dst, size_t max, const char *hex)
{
    size_t n = strlen(hex) / 2;
    for (size_t i = 0; i < n && i < max; i++) {
        unsigned v;
        sscanf(hex + 2 * i, "%2x", &v);
        dst[i] = v;
    }
}

void flash_set_otp(const char *esn, const char *imei)
{
    static const char DEF_ESN[] = "12345678", DEF_IMEI[] = "490154203237518";
    static const uint8_t ESN_KEY[] = { 0x32, 0xE5, 0xF7, 0x03 };
    if (!esn) esn = DEF_ESN;
    if (!imei) imei = DEF_IMEI;
    char h0[64], h1[64];
    /* otp.cpp esnToOtp: "0200" + 4 bytes (esn bytes LSB first ^ key) + "00000000" */
    int k = snprintf(h0, sizeof h0, "0200");
    for (int i = 0; i < 4; i++) {
        unsigned v;
        sscanf(esn + (3 - i) * 2, "%2x", &v);
        k += snprintf(h0 + k, sizeof h0 - k, "%02X", (v & 0xFF) ^ ESN_KEY[i]);
    }
    snprintf(h0 + k, sizeof h0 - k, "00000000");
    /* imeiToOtp: "0000" + digit pairs swapped (14 digits) + "FF" */
    k = snprintf(h1, sizeof h1, "0000");
    for (int i = 0; i + 1 < 15; i += 2) k += snprintf(h1 + k, sizeof h1 - k, "%c%c", imei[i + 1], imei[i]);
    snprintf(h1 + k, sizeof h1 - k, "FF");
    memset(F.otp0, 0xFF, sizeof F.otp0);
    F.otp0[0] = 0x0002;
    memset(F.otp1, 0xFF, sizeof F.otp1);
    hex_fill((uint8_t *)F.otp0, sizeof F.otp0, h0);
    hex_fill((uint8_t *)F.otp1, sizeof F.otp1, h1);
}

static void otp_program(bank_t *p, uint32_t off, uint32_t value, unsigned size)
{
    unsigned index = (off >> 1) & CFI_INDEX_MASK, di = 0;
    uint16_t *otp = NULL, lock_mask = 0;
    if (index >= OTP0_ADDR && index < OTP0_ADDR + OTP0_SIZE / 2) {
        di = index - OTP0_ADDR;
        otp = F.otp0;
        if (di) lock_mask = (di - 1) * 2 < OTP0_FACTORY ? 1 : 2;
    } else if (index >= OTP1_ADDR && index < OTP1_ADDR + OTP1_SIZE / 2) {
        di = index - OTP1_ADDR;
        otp = F.otp1;
        if (di) lock_mask = 1u << (((di - 1) * 2) / ((OTP1_SIZE - 2) / 16));
    }
    LOGW("flash", "<%u> OTP program [%u] %04x at index %03x (in memory only) pc=%08x", p->n, size, value, index, bus_cur_pc);
    if (!otp || size != 2 || (di && (otp[0] & lock_mask) == 0)) { p->status |= ST_PROG_ERR; return; }
    otp[di] &= value;
}

/* ---------------- reads ---------------- */
static uint32_t query_read(bank_t *p, uint32_t off)
{
    unsigned index = (off >> 1) & CFI_INDEX_MASK;
    F.st.queries++;
    if (index >= CFI_ADDR && index < CFI_ADDR + sizeof cfi_tab) return cfi_tab[index - CFI_ADDR];
    if (index >= PRI_ADDR && index < PRI_ADDR + sizeof pri_tab) return pri_tab[index - PRI_ADDR];
    if (index >= OTP0_ADDR && index < OTP0_ADDR + OTP0_SIZE / 2) return F.otp0[index - OTP0_ADDR];
    if (index >= OTP1_ADDR && index < OTP1_ADDR + OTP1_SIZE / 2) return F.otp1[index - OTP1_ADDR];
    switch (index) {
    case 0x00: return VID;
    case 0x01: return PID;
    case 0x02: {
        unsigned b = block_of(off);
        uint32_t v = (F.locked[b] ? 1 : 0) | (F.locked_down[b] ? 2 : 0);
        if (off - p->off < FLASH_EFA_SIZE) {
            int e = (off - p->off) / FLASH_EFA_BLOCK;
            v |= (F.efa_locked[e] ? 0x10 : 0) | (F.efa_locked_down[e] ? 0x20 : 0);
        }
        return v;
    }
    case 0x05: return CFG_CR;
    case 0x06: return CFG_EHCR;
    default:
        LOGD("flash", "<%u> read unknown query index %03x pc=%08x", p->n, index, bus_cur_pc);
        return 0xFFFF;
    }
}

static uint32_t io_read16(bank_t *p, uint32_t off)
{
    switch (p->cmd) {
    case 0x00: return array_read(off, 2);
    case 0x94: {
        uint32_t eo = off - p->off;
        if (eo + 2 > FLASH_EFA_SIZE) { err(p, "[EFA] read %08x out of range", F.a + off); return 0xFFFF; }
        return F.efa[eo] | F.efa[eo + 1] << 8;
    }
    case 0x90: case 0x98: return query_read(p, off);
    case 0x20: case 0x24: case 0x44: case 0x60: case 0x64: case 0x70: case 0xC0: case 0xE8: case 0xE9:
    case 0x41: case 0x40: case 0x10:
        F.st.status_reads++;
        return p->status;
    default:
        err(p, "read in unimplemented command %02x at %08x", p->cmd, F.a + off);
        return p->status;
    }
}

static uint32_t chip_read(uint32_t off, unsigned size)
{
    F.t_last = host_now_ns();
    bank_t *p = &F.bank[(off / FLASH_BANK_SIZE) % FLASH_NBANKS];
    if (p->cmd == 0) {
        if (p->b_none) bank_open_page(p, off);
        return array_read(off, size);
    }
    if (size == 2 && !(off & 1)) return io_read16(p, off);
    uint32_t v = 0;
    if (!(off & 1)) {
        for (unsigned i = 0; i < size; i += 2) v |= io_read16(p, off + i) << (i * 8);
    } else {
        v |= (io_read16(p, off - 1) >> 8) & 0xFF;
        for (unsigned i = 1; i < size; i += 2) v |= io_read16(p, off + i + 1) << (i * 8);
    }
    if (size < 4) v &= (1u << (size * 8)) - 1;
    return v;
}

/* ---------------- HLE of the RAM flash driver's hot loops ----------------
 * The FFS flash driver runs from RAM (A8FA7000, copy of A12F1CEC).  Per program operation it trapped on:
 *  - the copy into the chip's write buffer: buffered program A8FAA25C sends E9 + word count, then fills the buffer
 *    with its memcpy A8FAE5C4 (ldm 16 B / stm 2x8 B to B0) -> one SIGSEGV per stm, ~130 per 1 KB buffer;
 *  - the short-write loop A8FAA3A4 (< 5 halfwords: 41, data, then status A8FAA010 = 70 + read) -> 4 per halfword;
 *  - EBU write protection around every operation: A8FAAB30/A8FAAB7C call the SRAM helper 8AC94 through the veneer
 *    A8FAE7F0, which does ldr/str on BUSCONx (F00000E0) -> 4 traps per operation.
 * The runner patches these in RAM once the driver is there (checked on every chip command, so a re-copied driver is
 * patched again), each only if all the code it replaces is exactly the expected one.  The stubs do the SAME bus
 * accesses in the same order and sizes through bus_read/bus_write (chip model, EBU model and RAM see identical
 * writes and the guest gets identical registers/flags), just without one SIGSEGV per access.  EL71_FLASH_HLE=0
 * disables all three. */
typedef struct { uint32_t va; const uint32_t *w; unsigned n; } fl_code_t;
typedef struct {
    const char *name;
    uint32_t va;               /* patched address */
    bool literal;              /* true: replace the literal word at va with the slot; false: 8-byte veneer */
    unsigned slot;
    hle_fn fn;
    fl_code_t code[3];         /* must match before patching */
    bool off;                  /* refused (code differs / not writable) */
} fl_patch_t;

static bool fl_bad;
static bool fl_rd(uint32_t a, unsigned n, uint32_t *v)
{
    *v = 0;
    if (bus_read(a, n, v)) return true;
    fl_bad = true;
    return false;
}
static bool fl_wr(uint32_t a, unsigned n, uint32_t v)
{
    if (bus_write(a, n, v)) return true;
    fl_bad = true;
    return false;
}
static void fl_begin(cpu_regs_t *r) { bus_host_access++; bus_cur_pc = bus_cur_lr = r->r[14]; fl_bad = false; F.st.hle_calls++; }
static void fl_end(cpu_regs_t *r, const char *what)
{
    if (fl_bad && log_once(0x464C4D4300000000ull ^ r->r[14] ^ (uint64_t)(uintptr_t)what))
        LOGE("flash", "HLE %s (lr=%08x): bus error (the original code would have faulted)", what, r->r[14]);
    bus_host_access--;
}

/* host-accessible as is = the guest's own ldr/str would not trap there either (flash windows are never writable;
 * B0 is readable only in read-array mode), so a host memcpy gives the same result */
static bool plain(uint32_t a, uint32_t n, int prot)
{
    return a >= lowshadow_limit && (prot & PROT_WRITE ? mem_writable(a, n) : mem_readable(a, n));
}

/* A8FAE5C4 memcpy(src r0, dst r1, n r2); callers ignore r0-r3 afterwards (AAPCS) */
static void fl_memcpy(cpu_regs_t *r)
{
    uint32_t src = r->r[0], dst = r->r[1], n = r->r[2], v[4];
    fl_begin(r);
    if (n && (dst + n <= src || src + n <= dst) && plain(src, n, PROT_READ) && plain(dst, n, PROT_WRITE)) {
        memcpy((void *)(uintptr_t)dst, (const void *)(uintptr_t)src, n);       /* RAM -> RAM */
        n = 0;
    } else if (!((src | dst) & 3)) {
        for (uint32_t blk = n & ~15u; blk && !fl_bad; blk -= 16, n -= 16) {   /* ldm {r3-r6}; stm {r3,r4}; stm {r5,r6} */
            for (unsigned i = 0; i < 4; i++) fl_rd(src + 4 * i, 4, &v[i]);
            for (unsigned i = 0; i < 4 && !fl_bad; i++) fl_wr(dst + 4 * i, 4, v[i]);
            src += 16;
            dst += 16;
        }
        for (; n >= 4 && !fl_bad; n -= 4, src += 4, dst += 4)
            if (fl_rd(src, 4, &v[0])) fl_wr(dst, 4, v[0]);
    }
    if (!((src | dst) & 1))                      /* aligned tail or the 2-aligned case: halfwords, then a byte */
        for (; n >= 2 && !fl_bad; n -= 2, src += 2, dst += 2)
            if (fl_rd(src, 2, &v[0])) fl_wr(dst, 2, v[0]);
    for (; n && !fl_bad; n--, src++, dst++)
        if (fl_rd(src, 1, &v[0])) fl_wr(dst, 1, v[0]);
    fl_end(r, "memcpy");
}

/* A8FAA010 status check (r0 = chip address): 70, read; 1 = busy, 6/5/2/3/4 = error bits (2/3/4 also clear with 50) */
static void fl_status(uint32_t *R)
{
    uint32_t a = R[0], st;
    R[2] = a;
    R[0] = 0;
    R[3] = 0x70;
    fl_wr(a, 2, 0x70);
    fl_rd(a, 2, &st);
    R[3] = R[1] = st;
    if (!(st & 0x80)) R[0] = 1;
    else if (st & 0x40) R[0] = 6;
    else if (st & 0x04) R[0] = 5;
    else {
        unsigned code = st & 0x08 ? 2 : st & 0x10 ? 3 : st & 0x02 ? 4 : 0;
        if (code) { R[0] = code; R[3] = 0x50; fl_wr(a, 2, 0x50); }
    }
}

/* A8FAA3A4..A8FAA3D8: do { [r5]=41; [r5]=[r8]; do r0 = A8FAA010(r5) while r0 == 1; r5+=2; r8+=2 } while (--r7);
 * continues at A8FAA3DC with lr = A8FAA3C0 (the bl), flags of `cmp r7,#0` */
static void fl_wordloop(cpu_regs_t *r)
{
    uint32_t *R = r->r, v;
    fl_begin(r);
    if (!R[7] && log_once(0x464C574C00000000ull)) LOGE("flash", "HLE word program loop entered with r7 = 0 (original: endless)");
    do {
        R[0] = 0x41;
        fl_wr(R[5], 2, 0x41);
        fl_rd(R[8], 2, &v);
        R[0] = v;
        fl_wr(R[5], 2, v);
        unsigned guard = 0;
        do { R[0] = R[5]; fl_status(R); } while (R[0] == 1 && !fl_bad && ++guard < 1000000);
        R[5] += 2;
        R[8] += 2;
    } while (--R[7] && R[7] < 0x10000 && !fl_bad);
    R[14] = 0xA8FAA3C0;
    R[15] = 0xA8FAA3DC;
    r->cpsr = (r->cpsr & 0x0FFFFFFFu) | (R[7] ? 0x20000000u : 0x60000000u);   /* cmp r7,#0: C=1, Z=(r7==0) */
    fl_end(r, "word program");
}

/* 8AC94 (via the driver's veneer A8FAE7F0): EBU BUSCON[map[bank]] bit 31 = r1 (flash write protection) */
static void fl_ebu_wp(cpu_regs_t *r)
{
    uint32_t *R = r->r, idx, reg, v;
    fl_begin(r);
    uint32_t bank = R[0] & 0xFFFF, wp = R[1];
    fl_rd(0x83BF4 + 0x50 + 4 * bank, 4, &idx);       /* 8AC80 */
    fl_rd(0x8ADFC + 4 * idx, 4, &reg);                /* 8A120: BUSCON address table 8ADFC (literal 8A13C) */
    fl_rd(reg, 4, &v);
    R[0] = reg;
    R[2] = v & ~0x80000000u;
    R[1] = R[2] | (wp << 31);
    fl_wr(reg, 4, R[1]);
    fl_end(r, "EBU write protect");
}

static const uint32_t fl_memcpy_code[] = {
    0xE92D40F8, 0xE1A04000, 0xE1800001, 0xE2100003, 0xE1A06002, 0xE1A05001, 0x0A000002, 0xE3500002, 0x1A00001D,
    0xEA00000F, 0xE3D6700F, 0x0A000005, 0xE1A02007, 0xE1A01005, 0xE1A00004, 0xEB00004A, 0xE0844007, 0xE0855007,
    0xE0461007, 0xE1A00121, 0xE2016003, 0xE3500000, 0x14941004, 0x12400001, 0x14851004, 0x1AFFFFFA, 0xE1A000A6,
    0xE2066001, 0xE3500000, 0x10D410B2, 0x12400001, 0x10C510B2, 0x1AFFFFFA, 0xEA000004, 0xE5D40000, 0xE5C50000,
    0xE2855001, 0xE2844001, 0xE2466001, 0xE3560000, 0x1AFFFFF8, 0xE8BD80F8,
};
static const uint32_t fl_memcpy_blk[] = {    /* A8FAE730: 16-byte block copy it calls */
    0xE92D407F, 0xE0802002, 0xE8B00078, 0xE8A10018, 0xE8A10060, 0xE1500002, 0x1AFFFFFA, 0xE8BD807F,
};
static const uint32_t fl_wordloop_code[] = {  /* A8FAA3A4..A8FAA3DB */
    0xE3A00041, 0xE1C500B0, 0xE1D800B0, 0xE1C500B0, 0xE1A00000, 0xE1A00005, 0xEBFFFF13, 0xE3500001, 0x0AFFFFFB,
    0xE2855002, 0xE2888002, 0xE2477001, 0xE3570000, 0x1AFFFFF1,
};
static const uint32_t fl_status_code[] = {    /* A8FAA010..A8FAA0AB */
    0xE1A02000, 0xE3A00000, 0xE3A03070, 0xE1C230B0, 0xE1D230B0, 0xE1A01003, 0xE1A00000, 0xE3110080, 0x1A000001,
    0xE3A00001, 0xEA00001A, 0xE3110040, 0x0A000001, 0xE3A00006, 0xEA000016, 0xE3110004, 0x0A000001, 0xE3A00005,
    0xEA000012, 0xE3110008, 0x0A000003, 0xE3A00002, 0xE3A03050, 0xE1C230B0, 0xEA00000C, 0xE3110010, 0x0A000003,
    0xE3A00003, 0xE3A03050, 0xE1C230B0, 0xEA000006, 0xE3110002, 0x0A000003, 0xE3A00004, 0xE3A03050, 0xE1C230B0,
    0xEA000000, 0xE1A00000, 0xE12FFF1E,
};
static const uint32_t fl_ebu_veneer[] = { 0xE51FF004, 0x0008AC94 };          /* A8FAE7F0 */
static const uint32_t fl_ebu_sram[] = {       /* 8AC80..8ACB3: map bank -> BUSCON index, then b 8A120 */
    0xE59F1008, 0xE0810100, 0xE5900050, 0xE12FFF1E, 0x00083BF4, 0xE92D4008, 0xE1A00800, 0xE1A00820, 0xE1A02001,
    0xEBFFFFF5, 0xE1A01002, 0xE8BD4008, 0xEAFFFD1A,
};
static const uint32_t fl_ebu_sram2[] = {      /* 8A120..8A13F: BUSCON bit 31 */
    0xE59F2014, 0xE7920100, 0xE5902000, 0xE3C22480, 0xE1821F81, 0xE5801000, 0xE12FFF1E, 0x0008ADFC,
};

#define C(a, arr) { (a), (arr), sizeof(arr) / 4 }
static fl_patch_t fl_patches[] = {
    { "memcpy to the chip buffer", 0xA8FAE5C4, false, 501, fl_memcpy,
      { C(0xA8FAE5C4, fl_memcpy_code), C(0xA8FAE730, fl_memcpy_blk) }, false },
    { "short program loop", 0xA8FAA3A4, false, 500, fl_wordloop,
      { C(0xA8FAA3A4, fl_wordloop_code), C(0xA8FAA010, fl_status_code) }, false },
    { "EBU write protect", 0xA8FAE7F4, true, 499, fl_ebu_wp,
      { C(0xA8FAE7F0, fl_ebu_veneer), C(0x8AC80, fl_ebu_sram), C(0x8A120, fl_ebu_sram2) }, false },
};
#undef C
static int fl_hle = -1;                 /* -1 not decided yet, 0 off, 1 on */

static bool fl_patched(const fl_patch_t *pt)
{
    const uint32_t *w = (const uint32_t *)(uintptr_t)pt->va;
    if (pt->literal) return w[0] == HLE_SLOT_ADDR(pt->slot);
    return w[0] == 0xE51FF004 && w[1] == HLE_SLOT_ADDR(pt->slot);
}

static void fl_hle_check(void)
{
    if (fl_hle < 0) {
        const char *e = getenv("EL71_FLASH_HLE");
        fl_hle = !(e && *e == '0');
        if (!fl_hle) LOGI("flash", "EL71_FLASH_HLE=0: flash driver loops not HLE'd (every chip access traps)");
    }
    if (!fl_hle) return;
    for (unsigned i = 0; i < ARRAY_SIZE(fl_patches); i++) {
        fl_patch_t *pt = &fl_patches[i];
        if (pt->off || !mem_readable(pt->va, 8) || fl_patched(pt)) continue;
        bool ok = true;
        for (unsigned c = 0; c < 3 && pt->code[c].w && ok; c++)
            ok = mem_readable(pt->code[c].va, 4 * pt->code[c].n) &&
                 !memcmp((const void *)(uintptr_t)pt->code[c].va, pt->code[c].w, 4 * pt->code[c].n);
        if (!ok) {                       /* not (yet) the expected driver: maybe the copy is not done; recheck later */
            continue;
        }
        if (!mem_writable(pt->va, 8)) {
            LOGW("flash", "HLE %s: %08x not writable on the host, left as is", pt->name, pt->va);
            pt->off = true;
            continue;
        }
        static bool bound[ARRAY_SIZE(fl_patches)];
        if (!bound[i]) { hle_bind_fn(pt->slot, (void *)pt->fn, HLE_NOCOUNT, pt->name); bound[i] = true; }
        uint32_t w[2] = { 0xE51FF004, HLE_SLOT_ADDR(pt->slot) };
        if (pt->literal) memcpy((void *)(uintptr_t)pt->va, &w[1], 4);
        else memcpy((void *)(uintptr_t)pt->va, w, 8);
        __builtin___clear_cache((char *)(uintptr_t)pt->va, (char *)(uintptr_t)(pt->va + 8));
        F.st.hle_patches++;
        LOGI("flash", "HLE %s: %08x -> slot %u%s", pt->name, pt->va, pt->slot,
             F.st.hle_patches > ARRAY_SIZE(fl_patches) ? " (again: driver re-copied)" : "");
    }
}

/* ---------------- command automaton (flash.c flash_io_write) ---------------- */
static void bank_reset(bank_t *p)
{
    p->buf_size = p->buf_index = p->buf_next = 0;
    p->cmd = 0;
    p->wcycle = 0;
}

static bool lock_command(bank_t *p, uint32_t off, uint32_t value)
{
    if (value == 0xFF || value == 0x03 || value == 0x04) {
        if (value != 0xFF) LOGD("flash", "<%u> program (enhanced) configuration register %08x", p->n, F.a + off);
        bank_reset(p);
        return true;
    }
    if (value != 0x01 && value != 0xD0 && value != 0x2F) return false;
    unsigned b = block_of(off);
    F.st.lock_cmds++;
    if (value == 0x01) F.locked[b] = true;
    else if (value == 0xD0) F.locked[b] = false;
    else F.locked[b] = F.locked_down[b] = true;
    LOGD("flash", "<%u> %s block %08x", p->n, value == 1 ? "lock" : value == 0xD0 ? "unlock" : "lock-down", F.a + b * FLASH_BLOCK_SIZE);
    p->wcycle = 0;
    p->status |= ST_READY;
    return true;
}

static bool efa_lock(bank_t *p, uint32_t off, uint32_t value)
{
    int e = efa_block(p, off);
    if (e < 0) return true;
    if (value == 0x01) F.efa_locked[e] = true;
    else if (value == 0xD0) F.efa_locked[e] = false;
    else if (value == 0x2F) F.efa_locked[e] = F.efa_locked_down[e] = true;
    else return false;
    p->wcycle = 0;
    p->status |= ST_READY;
    return true;
}

static void efa_erase(bank_t *p, uint32_t off)
{
    int e = efa_block(p, off);
    if (e < 0) return;
    if (F.efa_locked[e]) { p->status |= ST_LOCKED; return; }
    LOGI("flash", "<%u> erase EFA block %u", p->n, e);
    memset(F.efa + e * FLASH_EFA_BLOCK, 0xFF, FLASH_EFA_BLOCK);
    efa_save(e * FLASH_EFA_BLOCK, FLASH_EFA_BLOCK);
}

static void efa_program(bank_t *p, uint32_t off, uint32_t value, unsigned size)
{
    int e = efa_block(p, off);
    uint32_t eo = off - p->off;
    if (e < 0 || eo + size > FLASH_EFA_SIZE) return;
    if (F.efa_locked[e]) { p->status |= ST_LOCKED; return; }
    bool changed = false;
    for (unsigned i = 0; i < size; i++) {
        uint8_t o = F.efa[eo + i], n = o & (value >> (8 * i));
        F.efa[eo + i] = n;
        changed |= o != n;
    }
    if (changed) efa_save(eo, size);
}

static void blank_check(bank_t *p, uint32_t off)
{
    unsigned b = block_of(off);
    bool blank = true;
    static uint8_t buf[FLASH_BLOCK_SIZE];
    int fd = F.fd >= 0 ? F.fd : mem_flash_fd;
    if (pread(fd, buf, FLASH_BLOCK_SIZE, b * FLASH_BLOCK_SIZE) != FLASH_BLOCK_SIZE) blank = false;
    else for (uint32_t i = 0; i < FLASH_BLOCK_SIZE && blank; i++) blank = buf[i] == 0xFF;
    p->status &= ~ST_ERASE_ERR;
    if (!blank) p->status |= ST_ERASE_ERR;
    p->status |= ST_READY;
    p->cmd = 0x70;
    p->wcycle = 0;
}

static void block_erase(bank_t *p, uint32_t off)
{
    uint32_t mask = ~(FLASH_BLOCK_SIZE - 1), base = p->cmd_addr & mask;
    if ((off & mask) != base) {
        err(p, "erase confirm %08x in another block than setup %08x", F.a + off, F.a + p->cmd_addr);
        p->status |= ST_SEQ_ERR;
        return;
    }
    if (F.locked[block_of(base)]) { p->status |= ST_LOCKED; return; }
    if (F.fd < 0) { err(p, "erase %08x: flash is read-only (no working copy)", F.a + base); return; }
    static uint8_t ff[FLASH_BLOCK_SIZE];
    if (ff[0] != 0xFF) memset(ff, 0xFF, sizeof ff);
    uint64_t t0 = clk_ns();
    if (pwrite(F.fd, ff, FLASH_BLOCK_SIZE, base) != FLASH_BLOCK_SIZE) die("flash: erase pwrite %08x: %s", base, strerror(errno));
    F.st.ns_io += clk_ns() - t0;
    F.st.erases++;
    LOGI("flash", "<%u> erase block %08x pc=%08x", p->n, F.a + base, bus_cur_pc);
    mark_dirty(base, FLASH_BLOCK_SIZE);
}

static void word_program(bank_t *p, uint32_t off, uint32_t value, unsigned size)
{
    F.st.programs++;
    if (F.locked[block_of(off)]) p->status |= ST_LOCKED;
    else data_write(p, off, value, size);
}

static bool buf_in_block(bank_t *p, uint32_t off, unsigned size)
{
    uint32_t bs = p->cmd_addr & ~(FLASH_BLOCK_SIZE - 1), be = bs + FLASH_BLOCK_SIZE;
    return off >= bs && off < be && size <= be - off;
}

static void buf_abort(bank_t *p, uint32_t off)
{
    /* not an error as such: the driver aborts on purpose (write 0xFFFF outside the block, A8FAA144) when it wants
     * to service an interrupt, then 50/FF and restarts the whole buffer */
    F.st.aborts++;
    LOGD("flash", "<%u> abort buffered program at %08x (setup at %08x) pc=%08x", p->n, F.a + off, F.a + p->cmd_addr, bus_cur_pc);
    p->buf_size = p->buf_index = p->buf_next = 0;
    p->cmd = 0x70;
    p->wcycle = 0;
    p->status |= ST_READY | ST_SEQ_ERR;
}

static void buf_add(bank_t *p, uint32_t off, uint32_t value, unsigned size)
{
    if ((size != 2 && size != 4) || !buf_in_block(p, off, size)) { buf_abort(p, off); return; }
    for (unsigned i = 0; i < size; i += 2) {
        fbuf_t *e = NULL;
        if (off + i < p->buf_next) {             /* rewrite of an address already in the buffer? (rare) */
            for (uint32_t j = 0; j < p->buf_index; j++)
                if (p->buf[j].off == off + i) { e = &p->buf[j]; break; }
        }
        if (!e) {
            e = &p->buf[p->buf_index++];
            e->off = off + i;
            if (off + i + 2 > p->buf_next) p->buf_next = off + i + 2;
        }
        e->val = value >> (i * 8);
        if (p->buf_index == p->buf_size) break;
    }
    if (p->buf_index == p->buf_size) p->wcycle++;
}

/* the whole buffer in one read-modify-write of the span it covers (was: pread+pwrite per halfword); same result,
 * entries are distinct halfwords of one block (buf_add) */
static void buf_commit(bank_t *p)
{
    F.st.buffered++;
    if (F.locked[block_of(p->cmd_addr)]) p->status |= ST_LOCKED;
    else if (F.fd < 0) err(p, "program %08x: flash is read-only (no working copy)", F.a + p->cmd_addr);
    else if (p->buf_size) {
        uint32_t lo = p->buf[0].off, hi = lo;
        for (uint32_t i = 0; i < p->buf_size; i++) {
            if (p->buf[i].off < lo) lo = p->buf[i].off;
            if (p->buf[i].off > hi) hi = p->buf[i].off;
        }
        hi += 2;
        if (hi > F.len) err(p, "program %08x beyond image", F.a + hi - 2);
        else {
            static uint8_t span[FLASH_BLOCK_SIZE];
            uint32_t n = hi - lo;
            uint64_t t0 = clk_ns();
            if (pread(F.fd, span, n, lo) != (ssize_t)n) die("flash: pread %08x+%x: %s", lo, n, strerror(errno));
            for (uint32_t i = 0; i < p->buf_size; i++) {
                uint8_t *d = span + (p->buf[i].off - lo);
                d[0] &= p->buf[i].val;
                d[1] &= p->buf[i].val >> 8;
            }
            if (pwrite(F.fd, span, n, lo) != (ssize_t)n) die("flash: pwrite %08x+%x: %s", lo, n, strerror(errno));
            F.st.prog_bytes += 2 * p->buf_size;
            mark_dirty(lo, n);
            F.st.ns_io += clk_ns() - t0;
        }
    }
    p->buf_size = p->buf_index = p->buf_next = 0;
    p->wcycle = 0;
    p->status |= ST_READY;
}

static void chip_write(uint32_t off, uint32_t value, unsigned size)
{
    F.t_last = host_now_ns();
    bank_t *p = &F.bank[(off / FLASH_BANK_SIZE) % FLASH_NBANKS];
    bool valid = false;
    if (p->wcycle == 0) {
        valid = true;
        p->cmd_addr = off;
        F.st.cmds++;
        if (fl_hle != 0 && F.a == FLASH_BASE && (cp15.sctlr & SCTLR_M)) fl_hle_check();
        LOGT("flash", "<%u> cmd %02x at %08x pc=%08x", p->n, value, F.a + off, bus_cur_pc);
        switch (value) {
        case 0xFF: case 0x00: case 0xAA: case 0x55: case 0xF0: bank_reset(p); break;   /* read array / AMD probe */
        case 0x70: case 0x90: case 0x98: p->cmd = value; break;
        case 0x94: p->cmd = value; break;                                              /* read EFA */
        case 0x50: p->status &= ~ST_ERRORS; break;                                     /* clear status */
        case 0x10: case 0x41: case 0x40: case 0x44: case 0x80: case 0x60: case 0x64: case 0xC0: case 0xBC:
            p->cmd = value;
            p->wcycle++;
            break;
        case 0xE8: case 0xE9: case 0x20: case 0x24:
            p->cmd = value;
            p->wcycle++;
            p->status |= ST_READY;
            break;
        case 0xB0: break;                                                              /* suspend: ops are instant */
        default:
            LOGW("flash", "<%u> unknown command %02x at %08x pc=%08x -> read array", p->n, value, F.a + off, bus_cur_pc);
            bank_reset(p);
            break;
        }
    } else if (p->wcycle == 1) {
        switch (p->cmd) {
        case 0x70: case 0x90: case 0x98:
            if (value == 0xFF) { valid = true; bank_reset(p); }
            break;
        case 0x60: valid = lock_command(p, off, value); break;
        case 0x64: valid = efa_lock(p, off, value); break;
        case 0xBC:
            if (value == 0xD0) { blank_check(p, off); valid = true; }
            break;
        case 0x20:
            if (value == 0xD0) { block_erase(p, off); valid = true; p->wcycle = 0; p->status |= ST_READY; }
            break;
        case 0x24:
            if (value == 0xD0) { efa_erase(p, off); valid = true; p->wcycle = 0; p->status |= ST_READY; }
            break;
        case 0xE9: case 0xE8:
            valid = true;
            if (!buf_in_block(p, off, size) || (value & 0xFFFF) + 1 > BUF_MAX) buf_abort(p, off);
            else {
                p->buf_size = (value & 0xFFFF) + 1;
                p->buf_index = 0;
                p->wcycle++;
            }
            break;
        case 0x10: case 0x40: case 0x41:
            valid = true;
            word_program(p, off, value, size);
            p->wcycle = 0;
            p->status |= ST_READY;
            break;
        case 0x44:
            valid = true;
            efa_program(p, off, value, size);
            p->wcycle = 0;
            p->status |= ST_READY;
            break;
        case 0xC0:
            valid = true;
            otp_program(p, off, value, size);
            p->wcycle = 0;
            p->status |= ST_READY;
            break;
        }
    } else if (p->wcycle == 2) {
        if (p->cmd == 0xE8 || p->cmd == 0xE9) { valid = true; buf_add(p, off, value, size); }
    } else if (p->wcycle == 3) {
        if (p->cmd == 0xE8 || p->cmd == 0xE9) {
            valid = true;
            if (value != 0xD0 || !buf_in_block(p, off, size)) buf_abort(p, off);
            else buf_commit(p);
        }
    }
    if (!valid) {
        err(p, "unimplemented cycle %u for command %02x [addr %08x value %08x] -> read array", p->wcycle, p->cmd,
            F.a + off, value);
        bank_reset(p);
    }
    bank_apply_prot(p);
}

/* ---------------- MMIO glue ---------------- */
static uint32_t ov_read(uint32_t va, unsigned size)
{
    uint32_t v = 0;
    if (mmu_host_prot(va) & PROT_READ) memcpy(&v, (void *)(uintptr_t)va, size);
    else if (log_once(0x464C4F5600000000ull | va)) LOGW("flash", "read of unreadable remapped page %08x pc=%08x", va, bus_cur_pc);
    return v;
}

static uint32_t a_read(void *o, uint32_t off, unsigned size)
{
    if (is_override(F.a + off)) return ov_read(F.a + off, size);
    if (!F.bank[(off / FLASH_BANK_SIZE) % FLASH_NBANKS].a_none) return array_read(off, size);   /* cached view */
    return chip_read(off, size);
}

static void a_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t va = F.a + off;
    if (is_override(va)) {
        if (mmu_host_prot(va) & PROT_WRITE) memcpy((void *)(uintptr_t)va, &val, size);
        else if (log_once(0x464C4F5700000000ull | va))
            LOGW("flash", "write to read-only remapped page %08x <- %08x pc=%08x (data abort on hw; ignored)", va, val, bus_cur_pc);
        return;
    }
    chip_write(off, val, size);
}

static uint32_t b_read(void *o, uint32_t off, unsigned size) { return chip_read(off, size); }
static void b_write(void *o, uint32_t off, uint32_t val, unsigned size) { chip_write(off, val, size); }

static const mmio_ops_t a_ops = { a_read, a_write }, b_ops = { b_read, b_write };

static int exec_fault(cpu_regs_t *r, uint32_t addr, bool is_exec)
{
    if (!F.attached || !is_exec || addr - F.a >= F.len) return TRAP_UNHANDLED;
    bank_t *p = &F.bank[(addr - F.a) / FLASH_BANK_SIZE];
    if (!p->a_none || is_override(addr)) return TRAP_UNHANDLED;
    uint32_t pg = addr & ~0xFFFu;
    if (mprotect((void *)(uintptr_t)pg, 0x1000, PROT_READ | PROT_EXEC)) return TRAP_UNHANDLED;
    F.st.exec_windows++;
    if (log_once(0x464C455800000000ull | r->r[15]))
        LOGW("flash", "<%u> execution at %08x while the partition is in command mode %02x (lr=%08x): page opened",
             p->n, r->r[15], p->cmd, r->r[14]);
    return TRAP_RETRY;
}

int flash_attach(uint32_t a, uint32_t b, uint32_t len, int fd)
{
    memset(F.bank, 0, sizeof F.bank);
    F.a = a;
    F.b = b;
    F.len = len;
    F.fd = fd;
    for (unsigned i = 0; i < FLASH_NBANKS; i++) {
        F.bank[i].n = i;
        F.bank[i].off = i * FLASH_BANK_SIZE;
        F.bank[i].status = ST_READY;
        if (F.bank[i].off < len) {
            uint32_t size = len - F.bank[i].off < FLASH_BANK_SIZE ? len - F.bank[i].off : FLASH_BANK_SIZE;
            mem_note(a + F.bank[i].off, size, PROT_READ | PROT_EXEC, a_names[i]);
            mem_note(b + F.bank[i].off, size, PROT_READ, b_names[i]);
        }
    }
    for (unsigned i = 0; i < FLASH_NBLOCKS; i++) { F.locked[i] = true; F.locked_down[i] = false; }
    for (unsigned i = 0; i < ARRAY_SIZE(F.efa_locked); i++) { F.efa_locked[i] = true; F.efa_locked_down[i] = false; }
    if (mmio_map(a, FLASH_SIZE, &a_ops, NULL, "flash") || mmio_map(b, FLASH_SIZE, &b_ops, NULL, "flash-b0")) return -1;
    static uint32_t hooked[4];                   /* trap.c has no unregister; the hook checks F.attached/range */
    unsigned h = 0;
    while (h < ARRAY_SIZE(hooked) && hooked[h] && hooked[h] != a) h++;
    if (h < ARRAY_SIZE(hooked) && !hooked[h]) {
        trap_register_fault(a, a + FLASH_SIZE, exec_fault);
        hooked[h] = a;
    }
    F.attached = true;
    F.t_start = host_now_ns();
    return 0;
}

void flash_detach(void)
{
    if (!F.attached) return;
    for (unsigned i = 0; i < FLASH_NBANKS; i++) { F.bank[i].cmd = 0; bank_apply_prot(&F.bank[i]); bank_open_b(&F.bank[i]); }
    mmio_unmap(F.a);
    mmio_unmap(F.b);
    F.attached = false;
}

/* ---------------- working copy ---------------- */
static char *strcat3(const char *a, const char *b)
{
    char *s = malloc(strlen(a) + strlen(b) + 1);
    strcpy(s, a);
    strcat(s, b);
    return s;
}

static void copy_range(int in, int out, off_t off, size_t len)
{
    off_t io = off, oo = off;
    while (len) {
        ssize_t n = syscall(SYS_copy_file_range, in, &io, out, &oo, len, 0);
        if (n <= 0) break;
        len -= n;
    }
    if (!len) return;
    static char *buf;
    if (!buf) buf = malloc(1 << 20);
    while (len) {
        size_t chunk = len > (1u << 20) ? 1u << 20 : len;
        ssize_t n = pread(in, buf, chunk, io);
        if (n <= 0) die("flash: copy read @%llx: %s", (long long)io, n ? strerror(errno) : "EOF");
        if (pwrite(out, buf, n, oo) != n) die("flash: copy write @%llx: %s", (long long)oo, strerror(errno));
        io += n;
        oo += n;
        len -= n;
    }
}

static void meta_save(void)
{
    if (!meta_path) return;
    char tmp[4096];
    snprintf(tmp, sizeof tmp, "%s.tmp", meta_path);
    FILE *f = fopen(tmp, "w");
    if (!f) { LOGE("flash", "%s: %s", tmp, strerror(errno)); return; }
    fprintf(f, "el71-native flash working copy v1\nbase %s\nstamp %lld %lld.%09ld\ndirty ", base_path ? base_path : "?",
            (long long)base_st.st_size, (long long)base_st.st_mtim.tv_sec, base_st.st_mtim.tv_nsec);
    for (unsigned i = 0; i < sizeof F.dirty; i++) fprintf(f, "%02x", F.dirty[i]);
    fprintf(f, "\n");
    fclose(f);
    if (rename(tmp, meta_path)) LOGE("flash", "rename %s: %s", meta_path, strerror(errno));
}

/* returns true if meta was read and its stamp matches the base */
static bool meta_load(bool *stamp_ok)
{
    *stamp_ok = false;
    FILE *f = fopen(meta_path, "r");
    if (!f) return false;
    char line[512];
    long long size = -1, sec = -1, nsec = -1;
    bool have_dirty = false;
    while (fgets(line, sizeof line, f)) {
        if (!strncmp(line, "stamp ", 6)) sscanf(line + 6, "%lld %lld.%lld", &size, &sec, &nsec);
        else if (!strncmp(line, "dirty ", 6) && strlen(line) >= 6 + 2 * sizeof F.dirty) {
            for (unsigned i = 0; i < sizeof F.dirty; i++) {
                unsigned v;
                sscanf(line + 6 + 2 * i, "%2x", &v);
                F.dirty[i] = v;
            }
            have_dirty = true;
        }
    }
    fclose(f);
    *stamp_ok = size == (long long)base_st.st_size && sec == (long long)base_st.st_mtim.tv_sec &&
                nsec == (long long)base_st.st_mtim.tv_nsec;
    return have_dirty;
}

static unsigned ndirty(void)
{
    unsigned n = 0;
    for (unsigned i = 0; i < FLASH_NBLOCKS; i++) n += F.dirty[i >> 3] >> (i & 7) & 1;
    return n;
}

static void build_work(const char *reason, int old_fd)
{
    char *tmp = strcat3(work_path, ".tmp");
    int in = open(base_path, O_RDONLY | O_CLOEXEC);
    int out = open(tmp, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (in < 0 || out < 0) die("flash: cannot create working copy %s from %s: %s", tmp, base_path, strerror(errno));
    copy_range(in, out, 0, base_st.st_size);
    unsigned carried = 0;
    if (old_fd >= 0)
        for (unsigned i = 0; i < FLASH_NBLOCKS; i++)
            if ((F.dirty[i >> 3] >> (i & 7) & 1) && (off_t)(i + 1) * FLASH_BLOCK_SIZE <= base_st.st_size) {
                copy_range(old_fd, out, (off_t)i * FLASH_BLOCK_SIZE, FLASH_BLOCK_SIZE);
                carried++;
            }
    if (old_fd < 0) memset(F.dirty, 0, sizeof F.dirty);
    close(in);
    close(out);
    if (rename(tmp, work_path)) die("flash: rename %s: %s", work_path, strerror(errno));
    free(tmp);
    LOGI("flash", "working copy %s %s from %s (%u written blocks carried over)", work_path, reason, base_path, carried);
    meta_save();
}

const char *flash_prepare_image(const char *image)
{
    base_path = strdup(image);
    if (stat(image, &base_st)) die("flash: %s: %s", image, strerror(errno));
    work_path = flash_opt_work ? strdup(flash_opt_work) : strcat3(image, ".work");
    meta_path = strcat3(work_path, ".meta");
    efa_path = strcat3(work_path, ".efa");
    struct stat ws;
    if (!stat(work_path, &ws) && ws.st_ino == base_st.st_ino && ws.st_dev == base_st.st_dev) {
        LOGW("flash", "--flash-work is the image itself: firmware writes go straight into %s", image);
        free(meta_path);
        meta_path = NULL;
        return work_path;
    }
    if (flash_opt_reset || stat(work_path, &ws)) {
        if (flash_opt_reset) unlink(efa_path);
        build_work(flash_opt_reset ? "reset" : "created", -1);
        return work_path;
    }
    bool stamp_ok;
    bool have = meta_load(&stamp_ok);
    if (have && stamp_ok && ws.st_size == base_st.st_size) {
        LOGI("flash", "working copy %s (%u blocks written by the firmware so far)", work_path, ndirty());
        return work_path;
    }
    int old = open(work_path, O_RDONLY | O_CLOEXEC);
    if (old < 0) die("flash: %s: %s", work_path, strerror(errno));
    if (!have) {                    /* no bookkeeping: treat blocks that differ from the base as written */
        int in = open(base_path, O_RDONLY | O_CLOEXEC);
        uint8_t *x = malloc(FLASH_BLOCK_SIZE), *y = malloc(FLASH_BLOCK_SIZE);
        memset(F.dirty, 0, sizeof F.dirty);
        for (unsigned i = 0; i < FLASH_NBLOCKS && (off_t)(i + 1) * FLASH_BLOCK_SIZE <= base_st.st_size; i++)
            if (pread(in, x, FLASH_BLOCK_SIZE, (off_t)i * FLASH_BLOCK_SIZE) != FLASH_BLOCK_SIZE ||
                pread(old, y, FLASH_BLOCK_SIZE, (off_t)i * FLASH_BLOCK_SIZE) != FLASH_BLOCK_SIZE ||
                memcmp(x, y, FLASH_BLOCK_SIZE))
                F.dirty[i >> 3] |= 1u << (i & 7);
        free(x);
        free(y);
        close(in);
        LOGW("flash", "%s has no .meta: %u blocks differ from the base, treated as firmware-written", work_path, ndirty());
    }
    if (have && stamp_ok && ws.st_size == base_st.st_size) { close(old); return work_path; }
    if (!have && ws.st_size == base_st.st_size) {
        /* unknown history but same size: keep the file as is, just start bookkeeping */
        close(old);
        meta_save();
        return work_path;
    }
    build_work("rebuilt (base image changed)", old);
    close(old);
    return work_path;
}

void flash_workcopy_close(void)
{
    free(work_path); free(meta_path); free(efa_path); free(base_path);
    work_path = meta_path = efa_path = base_path = NULL;
}

/* ---------------- ESN file ---------------- */
static bool esn_get(const char *path, const char *key, char *out, size_t n)
{
    FILE *f = fopen(path, "r");
    if (!f) return false;
    char line[512];
    size_t kl = strlen(key);
    bool ok = false;
    while (fgets(line, sizeof line, f)) {
        char *s = line;
        while (isspace((unsigned char)*s)) s++;
        if (strncmp(s, key, kl)) continue;
        s += kl;
        while (*s == ' ' || *s == '=' || *s == '"') s++;
        size_t i = 0;
        while (s[i] && s[i] != '"' && s[i] != '\n' && i + 1 < n) { out[i] = s[i]; i++; }
        out[i] = 0;
        ok = i > 0;
        break;
    }
    fclose(f);
    return ok;
}

static void load_otp(void)
{
    const char *img = base_path ? base_path : g_opts.image;
    char *cand[3] = { 0 };
    int nc = 0;
    if (flash_opt_esn) cand[nc++] = strdup(flash_opt_esn);
    else if (img) {
        cand[nc++] = strcat3(img, ".esn");
        const char *sl = strrchr(img, '/');
        char dir[1024];
        snprintf(dir, sizeof dir, "%.*s", sl ? (int)(sl - img + 1) : 0, img);
        cand[nc++] = strcat3(dir, "../../fwsrc/emu/el71-23oct-noelfpack.bin.esn");
    }
    char esn[32], imei[32];
    for (int i = 0; i < nc; i++) {
        bool e = esn_get(cand[i], "ESN", esn, sizeof esn), m = esn_get(cand[i], "IMEI", imei, sizeof imei);
        bool valid = e && m && strlen(esn) == 8 && strlen(imei) == 15;
        for (const char *c = esn; valid && *c; c++) valid = isxdigit((unsigned char)*c);
        for (const char *c = imei; valid && *c; c++) valid = isdigit((unsigned char)*c);
        if (valid) {
            flash_set_otp(esn, imei);
            LOGI("flash", "OTP: ESN/IMEI from %s", cand[i]);
            goto out;
        }
        if (flash_opt_esn) die("flash: --esn %s: no valid ESN=\"8 hex\" / IMEI=\"15 digits\" lines", cand[i]);
    }
    flash_set_otp(NULL, NULL);
    LOGW("flash", "OTP: no .esn file found (--esn FILE): emulator default ESN/IMEI -> expect SExit 0x202 (IMEI check)");
out:
    for (int i = 0; i < nc; i++) free(cand[i]);
}

/* ---------------- empty EBU chip selects ----------------
 * The boot code programs ADDRSEL2 = 90000000 and ADDRSEL3 = 80000000 (64 MB each) and probes them for a second
 * flash chip (CFI query 0x98 at +0xAAA).  EL71 has only CS0 flash + CS1 SDRAM: like pmb887x-emu's EBU
 * (ebu_unmapped_io_read) reads return all ones, writes are ignored. */
static uint32_t cs_read(void *o, uint32_t off, unsigned size)
{
    if (log_once(0x4542550000000000ull | (uint32_t)(uintptr_t)o))
        LOGI("flash", "empty chip select %s read at +%x pc=%08x -> all ones (logged once)", (const char *)o, off, bus_cur_pc);
    return size == 4 ? 0xFFFFFFFFu : (1u << (size * 8)) - 1;
}
static void cs_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    if (log_once(0x4542550100000000ull | (uint32_t)(uintptr_t)o))
        LOGI("flash", "empty chip select %s write +%x <- %x pc=%08x ignored (logged once)", (const char *)o, off, val, bus_cur_pc);
}
static const mmio_ops_t cs_ops = { cs_read, cs_write };

/* ---------------- device ---------------- */
static int flash_dev_init(void)
{
    if (mmio_map(0x80000000u, 0x08000000u, &cs_ops, (void *)"CS3", "ebu-cs3-empty") ||
        mmio_map(0x90000000u, 0x08000000u, &cs_ops, (void *)"CS2", "ebu-cs2-empty"))
        return -1;
    if (!mem_flash_len) return 0;                 /* no image (unit tests attach their own) */
    int fd = -1;
    if (work_path) {
        fd = open(work_path, O_RDWR | O_CLOEXEC);
        if (fd < 0) die("flash: %s: %s", work_path, strerror(errno));
    } else LOGW("flash", "image mapped without a working copy: programs/erases are refused");
    load_otp();
    memset(F.efa, 0xFF, sizeof F.efa);
    if (efa_path) {
        int e = open(efa_path, O_RDONLY | O_CLOEXEC);
        if (e >= 0) {
            if (read(e, F.efa, sizeof F.efa) != (ssize_t)sizeof F.efa) memset(F.efa, 0xFF, sizeof F.efa);
            close(e);
        }
    }
    if (flash_attach(FLASH_BASE, FLASH_ALIAS, mem_flash_len, fd)) return -1;
    LOGI("flash", "CFI %04x:%04x, %u partitions x 8 MB, 256 KB blocks, working copy %s", VID, PID, FLASH_NBANKS,
         work_path ? work_path : "(none: read-only)");
    return 0;
}

static void flash_dev_fini(void)
{
    if (!F.attached) return;
    flash_stats_t *s = &F.st;
    LOGI("flash", "cmds %llu, word programs %llu, buffered %llu (%llu bytes), erases %llu, queries %llu, status reads "
         "%llu, lock cmds %llu, buffer aborts %llu, mode switches %llu (lazy B0: %llu pages opened, %llu whole partitions), exec windows %llu, errors %llu; "
         "written blocks %u; host time: mprotect %.3f s, file I/O %.3f s; HLE calls %llu (patches %llu)",
         (unsigned long long)s->cmds, (unsigned long long)s->programs, (unsigned long long)s->buffered,
         (unsigned long long)s->prog_bytes, (unsigned long long)s->erases, (unsigned long long)s->queries,
         (unsigned long long)s->status_reads, (unsigned long long)s->lock_cmds, (unsigned long long)s->aborts,
         (unsigned long long)s->prot_switches, (unsigned long long)s->lazy_pages, (unsigned long long)s->lazy_opens,
         (unsigned long long)s->exec_windows, (unsigned long long)s->errors, ndirty(), s->ns_prot / 1e9, s->ns_io / 1e9,
         (unsigned long long)s->hle_calls, (unsigned long long)s->hle_patches);
    if (s->cmds)
        LOGI("flash", "last trapped chip access %.3f s after start, then none for %.3f s until exit",
             (F.t_last - F.t_start) / 1e9, (host_now_ns() - F.t_last) / 1e9);
    for (unsigned i = 0; i < FLASH_NBANKS; i++)
        if (F.bank[i].cmd) LOGI("flash", "  partition %u left in command mode %02x", i, F.bank[i].cmd);
    if (F.fd >= 0) fdatasync(F.fd);
}

EL71_DEVICE(flash, .init = flash_dev_init, .fini = flash_dev_fini, .prio = 20);

/* ---------------- host-side access for the flash mode (src/bootmode.c, src/flashview.c) ---------------- */
const char *flash_work_path(void) { return work_path; }
void flash_host_written(uint32_t off, uint32_t len) { if (len) mark_dirty(off, len); }
void flash_host_otp0(uint16_t *otp0, unsigned n)
{
    load_otp();
    for (unsigned i = 0; i < n && i < OTP0_SIZE / 2; i++) otp0[i] = F.otp0[i];
}
