/* crash.c — firmware crash: classification, crash report, crash screen with Restart / Exit, hang watchdog,
 * crash tests (crash.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <dirent.h>
#include <ucontext.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include "crash.h"
#include "log.h"
#include "mem.h"
#include "trap.h"
#include "hle.h"
#include "vcpu.h"
#include "nucleus.h"
#include "display.h"
#include "input.h"
#include "ipc.h"
#include "fb.h"
#include "btpad.h"
#include "flashled.h"
#include "bootfont.h"
#include "crashdump.h"
#include "exthp.h"

int crash_opt_screen;

static crash_info_t ci;
static struct { int kind; uint32_t addr; bool has_addr; } hint;
static volatile int in_crash;
static volatile int guest_started;

/* ---------------- classification ---------------- */
void crash_hint(int kind, uint32_t addr, bool has_addr)
{
    hint.kind = kind;
    hint.addr = addr;
    hint.has_addr = has_addr;
}

int crash_classify(const char *what, int h)
{
    if (h > CK_NONE && h < CK_NKINDS) return h;
    if (!what) return CK_FW_CHECK;
    static const struct { const char *s; int k; } pat[] = {
        { "HLE-SExit", CK_SEXIT },
        { "wild access", CK_DATA_ABORT }, { "data abort", CK_DATA_ABORT }, { "SIGBUS", CK_DATA_ABORT },
        { "jump to unmapped", CK_PREFETCH_ABORT }, { "unreadable pc", CK_PREFETCH_ABORT },
        { "execution in ITCM", CK_PREFETCH_ABORT },
        { "unknown instruction", CK_UNDEF }, { "unhandled coprocessor", CK_UNDEF },
        { "unsupported faulting insn", CK_UNDEF }, { "unhandled trap site", CK_UNDEF },
        { "missed svc", CK_MISSED_SVC },
        { "no system tick", CK_HANG },
        { "RUNNER BUG", CK_RUNNER },
    };
    for (size_t i = 0; i < ARRAY_SIZE(pat); i++)
        if (strstr(what, pat[i].s)) return pat[i].k;
    return CK_FW_CHECK;
}

const char *crash_kind_title(int k)
{
    switch (k) {
    case CK_SEXIT: return "The firmware stopped with an error (SExit).";
    case CK_DATA_ABORT: return "Bad memory access (data abort).";
    case CK_PREFETCH_ABORT: return "Jump to a bad address (prefetch abort).";
    case CK_UNDEF: return "Unknown instruction (undefined instruction).";
    case CK_MISSED_SVC: return "Unexpected system call (missed svc).";
    case CK_HANG: return "EL71 froze: no system tick.";
    case CK_RUNNER: return "Internal error of the EL71 runner.";
    default: return "The emulated OS kernel got into a bad state.";
    }
}

/* ---------------- SExit call site ---------------- */
#define SEXIT_TEXT_BUF 0xA8D94F44u     /* A04D3018(text, len) copies the optional text here (ghidra-el71/sexit.txt) */
static const uint32_t text_setters[] = { 0xA009B1E0u, 0xA04D3018u };

static bool rd32(uint32_t a, uint32_t *v) { if (!mem_readable(a, 4)) return false; *v = *(volatile uint32_t *)(uintptr_t)a; return true; }
static bool rd16(uint32_t a, uint32_t *v) { if (!mem_readable(a, 2)) return false; *v = *(volatile uint16_t *)(uintptr_t)a; return true; }

static uint32_t arm_imm(uint32_t insn)
{
    uint32_t i8 = insn & 0xFF, rot = ((insn >> 8) & 15) * 2;
    return rot ? (i8 >> rot) | (i8 << (32 - rot)) : i8;
}

/* BL/BLX at a (Thumb pair or ARM word) -> target, 0 if none */
static uint32_t bl_target(uint32_t a, bool thumb)
{
    uint32_t x, y;
    if (thumb) {
        if (!rd16(a, &x) || !rd16(a + 2, &y) || (x >> 11) != 0x1E) return 0;
        int32_t off = (int32_t)(((x & 0x7FF) << 12) | ((y & 0x7FF) << 1));
        if (off & 0x400000) off -= 0x800000;
        uint32_t t = a + 4 + (uint32_t)off;
        if ((y >> 11) == 0x1D) return t & ~3u;       /* BLX: to ARM */
        return (y >> 11) == 0x1F ? t : 0;
    }
    if (!rd32(a, &x)) return 0;
    if ((x & 0x0F000000u) != 0x0B000000u && (x >> 25) != 0x7D) return 0;
    int32_t off = (int32_t)((x & 0xFFFFFF) << 2);
    if (off & 0x2000000) off -= 0x4000000;
    return a + 8 + (uint32_t)off;
}

static bool rd8(uint32_t a, uint32_t *v) { if (!mem_readable(a, 1)) return false; *v = *(volatile uint8_t *)(uintptr_t)a; return true; }

static void copy_printable(char *dst, size_t n, uint32_t a, size_t max)
{
    size_t k = 0;
    for (size_t i = 0; i < max && k + 1 < n; i++) {
        uint32_t c;
        if (!rd8(a + i, &c) || !c) break;
        dst[k++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
    }
    dst[k] = 0;
}

bool crash_sexit_decode(const cpu_regs_t *r0, crash_info_t *o)
{
    cpu_regs_t r = *r0;
    bool thumb = r.cpsr & CPSR_T;
    uint32_t pc = r.r[15], at = pc + (thumb ? 2 : 4);
    bool reached = false;
    o->sx_ok = false;
    o->sx_module[0] = o->sx_text[0] = 0;
    for (int n = 0; n < 16 && !reached; n++) {
        uint32_t i;
        if (thumb) {
            if (!rd16(at, &i)) return false;
            unsigned rd = i & 7, rn = (i >> 3) & 7;
            if ((i >> 11) == 0x1E) { reached = true; break; }                     /* BL / BLX prefix */
            else if ((i >> 11) == 0x1C) {                                          /* b (shared SExit tail) */
                int32_t off = (int32_t)((i & 0x7FF) << 1);
                if (off & 0x800) off -= 0x1000;
                at = at + 4 + (uint32_t)off;
                continue;
            }
            else if ((i >> 11) == 0x04) r.r[(i >> 8) & 7] = i & 0xFF;              /* movs rd,#imm8 */
            else if ((i >> 11) == 0x09) {                                          /* ldr rd,[pc,#imm] */
                uint32_t v;
                if (!rd32(((at + 4) & ~3u) + (i & 0xFF) * 4, &v)) return false;
                r.r[(i >> 8) & 7] = v;
            } else if ((i >> 9) == 0x0E) r.r[rd] = r.r[rn] + ((i >> 6) & 7);       /* adds rd,rn,#imm3 */
            else if ((i >> 9) == 0x0F) r.r[rd] = r.r[rn] - ((i >> 6) & 7);         /* subs rd,rn,#imm3 */
            else if ((i >> 9) == 0x0C) r.r[rd] = r.r[rn] + r.r[(i >> 6) & 7];      /* adds rd,rn,rm */
            else if ((i >> 11) == 0x06) r.r[(i >> 8) & 7] += i & 0xFF;            /* adds rd,#imm8 */
            else if ((i >> 11) == 0x07) r.r[(i >> 8) & 7] -= i & 0xFF;            /* subs rd,#imm8 */
            else if ((i >> 11) == 0x00) r.r[rd] = r.r[rn] << ((i >> 6) & 31);     /* lsls rd,rm,#imm5 */
            else if ((i >> 11) == 0x14) r.r[(i >> 8) & 7] = ((at + 4) & ~3u) + (i & 0xFF) * 4;   /* adr */
            else if ((i >> 8) == 0x46) {                                           /* mov rd,rm (high) */
                unsigned d = (i & 7) | ((i >> 4) & 8), m = (i >> 3) & 15;
                if (d == 15 || m == 15) return false;
                r.r[d] = r.r[m];
            } else return false;
            at += 2;
        } else {
            if (!rd32(at, &i)) return false;
            if ((i >> 28) != 0xE && (i >> 25) != 0x7D) return false;               /* unconditional only */
            unsigned rd = (i >> 12) & 15, rn = (i >> 16) & 15;
            uint32_t vn = rn == 15 ? at + 8 : r.r[rn];
            if ((i & 0x0F000000u) == 0x0B000000u || (i >> 25) == 0x7D) { reached = true; break; }   /* BL / BLX */
            if ((i & 0x0F000000u) == 0x0A000000u) {                                /* b (shared SExit tail) */
                int32_t off = (int32_t)((i & 0xFFFFFF) << 2);
                if (off & 0x2000000) off -= 0x4000000;
                at = at + 8 + (uint32_t)off;
                continue;
            }
            if (rd == 15) return false;
            if ((i & 0x0FEF0000u) == 0x03A00000u) r.r[rd] = arm_imm(i);            /* mov rd,#imm */
            else if ((i & 0x0FEF0000u) == 0x03E00000u) r.r[rd] = ~arm_imm(i);      /* mvn rd,#imm */
            else if ((i & 0x0FEF0FF0u) == 0x01A00000u) r.r[rd] = r.r[i & 15];       /* mov rd,rm */
            else if ((i & 0x0FE00000u) == 0x02800000u) r.r[rd] = vn + arm_imm(i);   /* add rd,rn,#imm */
            else if ((i & 0x0FE00000u) == 0x02400000u) r.r[rd] = vn - arm_imm(i);   /* sub rd,rn,#imm */
            else if ((i & 0x0FE00000u) == 0x03800000u) r.r[rd] = vn | arm_imm(i);   /* orr rd,rn,#imm */
            else if ((i & 0x0F7F0000u) == 0x051F0000u) {                           /* ldr rd,[pc,#+-imm] */
                uint32_t v, a = (i & (1u << 23)) ? at + 8 + (i & 0xFFF) : at + 8 - (i & 0xFFF);
                if (!rd32(a, &v)) return false;
                r.r[rd] = v;
            } else return false;
            at += 4;
        }
    }
    if (!reached) return false;
    o->sx_code = r.r[0] & 0xFFFF;
    o->sx_type = r.r[2];
    o->sx_param = r.r[3];
    uint32_t m = r.r[1], hi, lo;
    o->sx_module_id = 0;
    if (rd8(m, &hi) && rd8(m + 1, &lo)) {
        o->sx_module_id = hi << 8 | lo;
        size_t k = 0;
        for (uint32_t a = m + 2; k + 1 < sizeof o->sx_module && k < 32; a++) {
            uint32_t c;
            if (!rd8(a, &c)) break;
            uint32_t ch = c & 0x7F;
            if (ch < 0x20 || ch >= 0x7F) { k = 0; break; }
            o->sx_module[k++] = (char)ch;
            if (c & 0x80) break;                                                   /* last char | 0x80 */
        }
        o->sx_module[k] = 0;
    }
    uint32_t t = bl_target(pc - 4, thumb);
    for (size_t i = 0; i < ARRAY_SIZE(text_setters); i++)
        if (t && t == text_setters[i]) copy_printable(o->sx_text, sizeof o->sx_text, SEXIT_TEXT_BUF, 32);
    o->sx_ok = true;
    return true;
}

/* ---------------- symbols ---------------- */
static const char *syms_path(void)
{
    static char p[512];
    const char *e = getenv("EL71_SYMS");
    if (e) return e;
    if (g_opts.hle_tsv) {
        const char *sl = strrchr(g_opts.hle_tsv, '/');
        snprintf(p, sizeof p, "%.*ssyms.tsv", sl ? (int)(sl - g_opts.hle_tsv + 1) : 0, g_opts.hle_tsv);
        return p;
    }
    return "patches/syms.tsv";
}

const char *crash_sym(uint32_t addr, char *buf, size_t n, const char *path)
{
    buf[0] = 0;
    if (addr >= FLASH_ALIAS && addr < FLASH_ALIAS + FLASH_SIZE) addr -= FLASH_ALIAS - FLASH_BASE;
    if (addr >= HLE_SLOT_BASE && addr < HLE_SLOT_BASE + 8u * HLE_NSLOTS) {
        snprintf(buf, n, "HLE %s", hle_slot_name((addr - HLE_SLOT_BASE) / 8));
        return buf;
    }
    if ((addr >= SDRAM_BASE && addr < 0xB0000000u) || exthp_owns(addr)) { snprintf(buf, n, "RAM code (ELF or patch)"); return buf; }
    if (host_pc(addr)) { snprintf(buf, n, "runner code"); return buf; }
    if (addr < FLASH_BASE || addr >= FLASH_BASE + FLASH_SIZE) return buf;
    FILE *f = fopen(path ? path : syms_path(), "r");
    if (!f) return buf;
    char line[160], best[96] = "";
    uint32_t best_a = 0;
    while (fgets(line, sizeof line, f)) {
        char *end;
        uint32_t a = (uint32_t)strtoul(line, &end, 16);
        if (end == line || a > addr) continue;
        if (a < best_a) continue;
        best_a = a;
        while (*end == '\t' || *end == ' ') end++;
        size_t l = strcspn(end, "\r\n");
        if (l >= sizeof best) l = sizeof best - 1;
        memcpy(best, end, l);
        best[l] = 0;
    }
    fclose(f);
    if (!best_a || addr - best_a > 0x10000) return buf;
    char nm[96];
    if (best[0]) snprintf(nm, sizeof nm, "%s", best);
    else snprintf(nm, sizeof nm, "fun_%08x", best_a);
    if (addr == best_a) snprintf(buf, n, "%s", nm);
    else snprintf(buf, n, "%s+0x%x", nm, addr - best_a);
    return buf;
}

/* ---------------- capture ---------------- */
#define NU_CURRENT_THREAD 0xA8D95BCCu

void crash_capture(const cpu_regs_t *r, const char *what, int exit_code)
{
    memset(&ci, 0, sizeof ci);
    ci.kind = crash_classify(what, hint.kind);
    ci.exit_code = exit_code;
    snprintf(ci.what, sizeof ci.what, "%s", what ? what : "");
    ci.has_addr = hint.has_addr;
    ci.addr = hint.addr;
    hint.kind = CK_NONE;
    hint.has_addr = false;
    ci.time = (long long)time(NULL);
    if (r) {
        ci.r = *r;
        ci.has_regs = true;
        if (ci.kind == CK_SEXIT) crash_sexit_decode(r, &ci);
        crash_sym(r->r[15], ci.pc_func, sizeof ci.pc_func, NULL);
        crash_sym(r->r[14] & ~1u, ci.lr_func, sizeof ci.lr_func, NULL);
    }
    uint32_t tcb;
    if (rd32(NU_CURRENT_THREAD, &tcb) && tcb && mem_readable(tcb + 0x10, 8)) copy_printable(ci.task, sizeof ci.task, tcb + 0x10, 8);
    if (strchr(ci.task, '?')) ci.task[0] = 0;              /* not a thread name (IRQ context, stale pointer) */
}

const crash_info_t *crash_last(void) { return &ci; }

/* ---------------- time ---------------- */
static int utc_offset_s(bool *known)
{
    const char *e = getenv("EL71_UTC_OFFSET");      /* "+0300" from runh.sh (`date +%z`) */
    if (e && (e[0] == '+' || e[0] == '-') && strlen(e) >= 5) {
        int v = atoi(e + 1), s = (v / 100) * 3600 + (v % 100) * 60;
        *known = true;
        return e[0] == '-' ? -s : s;
    }
    *known = false;
    return 0;
}

static void fmt_time(long long t, char *buf, size_t n, const char *fmt)
{
    bool known;
    int off = utc_offset_s(&known);
    time_t tt = (time_t)t;
    struct tm tm;
    if (known) { tt += off; gmtime_r(&tt, &tm); }
    else localtime_r(&tt, &tm);
    strftime(buf, n, fmt, &tm);
}

/* ---------------- report ---------------- */
static char report_txt[640];

static const char *report_dir(void)
{
    static char d[512];
    const char *e = getenv("EL71_CRASH_DIR");
    if (e && *e) return e;
    if (g_opts.png_dir) return g_opts.png_dir;
    if (g_opts.log_path) {
        const char *sl = strrchr(g_opts.log_path, '/');
        if (!sl) return ".";
        snprintf(d, sizeof d, "%.*s", (int)(sl - g_opts.log_path), g_opts.log_path);
        return d[0] ? d : "/";
    }
    return ".";
}

static int name_cmp(const void *a, const void *b) { return strcmp(*(char *const *)a, *(char *const *)b); }

static void prune_reports(const char *dir, int keep)
{
    static char names[256][64];
    static char *ptr[256];
    int n = 0;
    DIR *d = opendir(dir);
    if (!d) return;
    struct dirent *de;
    while ((de = readdir(d)) && n < 256) {
        size_t l = strlen(de->d_name);
        if (strncmp(de->d_name, "crash-", 6) || l < 10 || l >= 64 || strcmp(de->d_name + l - 4, ".txt")) continue;
        snprintf(names[n], sizeof names[n], "%s", de->d_name);
        ptr[n] = names[n];
        n++;
    }
    closedir(d);
    qsort(ptr, n, sizeof ptr[0], name_cmp);
    for (int i = 0; i < n - keep; i++) {
        char p[700];
        snprintf(p, sizeof p, "%s/%s", dir, ptr[i]);
        unlink(p);
        size_t l = strlen(p);
        memcpy(p + l - 4, ".png", 5);
        unlink(p);
        LOGI("crash", "old report %s removed (keep %d)", ptr[i], keep);
    }
}

static void write_log_tail(FILE *o, int lines)
{
    if (!g_opts.log_path) { fprintf(o, "(log goes to stderr: no tail)\n"); return; }
    log_flush();
    FILE *f = fopen(g_opts.log_path, "r");
    if (!f) { fprintf(o, "(cannot read %s)\n", g_opts.log_path); return; }
    static char buf[96 * 1024];
    fseek(f, 0, SEEK_END);
    long sz = ftell(f), from = sz > (long)sizeof buf - 1 ? sz - (long)sizeof buf + 1 : 0;
    fseek(f, from, SEEK_SET);
    size_t k = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[k] = 0;
    const char *p = buf + k;
    int seen = 0;
    while (p > buf) {
        p--;
        if (*p == '\n' && p + 1 < buf + k && ++seen > lines) { p++; break; }
    }
    if (from && p == buf) { const char *nl = strchr(buf, '\n'); if (nl) p = nl + 1; }   /* skip a cut first line */
    fprintf(o, "--- last %d lines of %s ---\n%s", lines, g_opts.log_path, p);
}

static void write_report(const char *txt, const char *png, const uint16_t *frame)
{
    FILE *o = fopen(txt, "w");
    if (!o) { LOGW("crash", "report %s: %s", txt, strerror(errno)); report_txt[0] = 0; return; }
    char tb[64];
    fmt_time(ci.time, tb, sizeof tb, "%Y-%m-%d %H:%M:%S %z");
    bool known;
    utc_offset_s(&known);
    if (known) { const char *e = getenv("EL71_UTC_OFFSET"); char *z = strrchr(tb, ' '); if (z) snprintf(z + 1, tb + sizeof tb - z - 1, "%s", e); }
    fprintf(o, "EL71 crash report\n");
    fprintf(o, "time:      %s\n", tb);
    fprintf(o, "reason:    %s\n", crash_kind_title(ci.kind));
    fprintf(o, "detail:    %s\n", ci.what);
    if (ci.sx_ok)
        fprintf(o, "sexit:     code 0x%04x type %u param 0x%x module 0x%04x \"%s\" text \"%s\"\n", ci.sx_code, ci.sx_type,
                ci.sx_param, ci.sx_module_id, ci.sx_module, ci.sx_text);
    if (ci.has_addr) fprintf(o, "address:   %08x\n", ci.addr);
    if (ci.has_regs) {
        fprintf(o, "pc:        %08x %s\n", ci.r.r[15], ci.pc_func);
        fprintf(o, "lr:        %08x %s\n", ci.r.r[14], ci.lr_func);
    }
    fprintf(o, "task:      %s\n", ci.task[0] ? ci.task : "-");
    fprintf(o, "exit code: %d\n", ci.exit_code);
    if (ci.has_regs) {
        const uint32_t *g = ci.r.r;
        fprintf(o, "\nregisters:\n");
        static const char *rn[16] = { "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp", "lr", "pc" };
        for (int i = 0; i < 16; i++) fprintf(o, " %-4s=%08x%s", rn[i], g[i], (i % 4 == 3) ? "\n" : "");
        fprintf(o, " cpsr=%08x%s vcpsr=%08x\n", ci.r.cpsr, (ci.r.cpsr & CPSR_T) ? " (Thumb)" : "", vcpu.cpsr);
        fprintf(o, "stack (sp=%08x):\n", g[13]);
        uint32_t sp = g[13] & ~3u;
        for (int row = 0; row < 8; row++) {
            fprintf(o, " [sp+%02x]", row * 32);
            for (int i = 0; i < 8; i++) {
                uint32_t v;
                if (rd32(sp + row * 32 + i * 4, &v)) fprintf(o, " %08x", v);
                else fprintf(o, " --------");
            }
            fputc('\n', o);
        }
    }
    fprintf(o, "\nscreenshot of the last EL71 frame: %s\n\n", png);
    write_log_tail(o, 200);
    fclose(o);
    if (png_write_rgb565(png, frame, LCD_W, LCD_H, LCD_W)) LOGW("crash", "screenshot %s failed", png);
    LOGW("crash", "report saved: %s (+ .png)", txt);
}

/* ---------------- drawing ---------------- */
#define RGB(r, g, b) (uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
#define COL_BG    RGB(16, 16, 24)
#define COL_TITLE RGB(190, 20, 20)
#define COL_TEXT  RGB(255, 255, 255)
#define COL_DIM   RGB(170, 170, 180)
#define COL_VAL   RGB(255, 220, 120)
#define COL_PATH  RGB(130, 200, 255)
#define COL_BAR   RGB(0, 0, 0)

static int glyph(int c)
{
    for (unsigned i = 0; i < ARRAY_SIZE(bootfont_cp); i++) if (bootfont_cp[i] == (unsigned)c) return (int)i;
    for (unsigned i = 0; i < ARRAY_SIZE(bootfont_cp); i++) if (bootfont_cp[i] == '?') return (int)i;
    return 0;
}

static void fill(uint16_t *pix, int x0, int y0, int x1, int y1, uint16_t c)
{
    for (int y = y0 < 0 ? 0 : y0; y < y1 && y < LCD_H; y++)
        for (int x = x0 < 0 ? 0 : x0; x < x1 && x < LCD_W; x++) pix[y * LCD_W + x] = c;
}

static int text(uint16_t *pix, int x, int y, const char *s, uint16_t col, int sc)
{
    for (; *s; s++, x += 8 * sc) {
        if (x + 8 * sc > LCD_W) break;
        const uint8_t *g = bootfont_bits[glyph((unsigned char)*s)];
        for (int r = 0; r < 16; r++)
            for (int b = 0; b < 8; b++)
                if (g[r] & (0x80 >> b)) fill(pix, x + b * sc, y + r * sc, x + (b + 1) * sc, y + (r + 1) * sc, col);
    }
    return x;
}

#define COLS 29                         /* 8 px glyphs, 4 px margins */
#define LH 16

/* word-wrap s into lines of <= COLS chars (break at spaces, '/', '_' or hard), draw at most max lines */
static int wrapped(uint16_t *pix, int y, const char *s, uint16_t col, int max, int indent)
{
    int lines = 0;
    while (*s && lines < max) {
        int w = COLS - indent;
        int l = (int)strlen(s);
        if (l > w) {
            int cut = w;
            for (int i = w; i > w / 2; i--) if (s[i] == ' ' || s[i - 1] == '_') { cut = i; break; }
            if (cut == w)                                     /* paths: after the last '/' that fits */
                for (int i = w; i > 0; i--) if (s[i - 1] == '/') { cut = i; break; }
            l = cut;
        }
        char line[COLS + 1];
        memcpy(line, s, l);
        line[l] = 0;
        text(pix, 4 + indent * 8, y, line, col, 1);
        y += LH;
        lines++;
        s += l;
        while (*s == ' ') s++;
    }
    return y;
}

/* "label value" with the value in another colour */
static int kv(uint16_t *pix, int y, const char *label, const char *val, uint16_t vcol)
{
    int x = text(pix, 4, y, label, COL_DIM, 1);
    text(pix, x + 8, y, val, vcol, 1);
    return y + LH;
}

void crash_draw(uint16_t *pix, const crash_info_t *c, const char *report, int secs_left, bool restart)
{
    char b[96];
    fill(pix, 0, 0, LCD_W, LCD_H, COL_BG);
    fill(pix, 0, 0, LCD_W, 40, COL_TITLE);
    text(pix, (LCD_W - 12 * 16) / 2, 4, "EL71 crashed", COL_TEXT, 2);
    /* bottom block first (countdown, report path), the details fill the space above it */
    int yb = LCD_H - 24 - LH, yr = yb;
    const char *rp = report && report[0] ? report : NULL;
    int rlines = 0;
    if (rp) {
        const char *o = strstr(rp, "/out/");
        if (o) rp = o + 1;                                   /* the short part: out/el71/crash-....txt */
        rlines = ((int)strlen(rp) + COLS - 1) / COLS;
        if (rlines > 2) rlines = 2;
        yr = yb - (rlines + 1) * LH - 2;
    }
    char ds[160];                                           /* memory dump: "Saving memory dump... 40%" / saved / failed */
    int dst = crashdump_status(ds, sizeof ds);
    int dlines = ds[0] ? ((int)strlen(ds) + COLS - 1) / COLS : 0;
    if (dlines > 2) dlines = 2;
    const int yd = yr - dlines * LH - (dlines ? 2 : 0);
    const int y_max = yd - 2 * LH;                          /* the time line always fits below the details */
    int y = 44;
    y = wrapped(pix, y, crash_kind_title(c->kind), COL_TEXT, 2, 0);
    y += 2;
    if (c->kind == CK_SEXIT && c->sx_ok) {
        if (c->sx_module[0]) y = kv(pix, y, "Module", c->sx_module, COL_VAL);
        snprintf(b, sizeof b, "0x%04X  type %u", c->sx_code, c->sx_type);
        y = kv(pix, y, "Code", b, COL_VAL);
        if (c->sx_text[0]) y = wrapped(pix, y, c->sx_text, COL_VAL, 1, 0);
    } else if (c->kind == CK_FW_CHECK || c->kind == CK_RUNNER || c->kind == CK_MISSED_SVC || c->kind == CK_HANG) {
        char w[sizeof c->what];
        snprintf(w, sizeof w, "%s", c->what);
        char *par = strstr(w, " (");
        if (par && c->kind == CK_HANG) *par = 0;             /* "no system tick for 60 s" */
        y = wrapped(pix, y, w, COL_DIM, 2, 0);
    }
    if (c->has_addr && y <= y_max) {
        snprintf(b, sizeof b, "%08X", c->addr);
        y = kv(pix, y, c->kind == CK_PREFETCH_ABORT ? "Jump to" : "Address", b, COL_VAL);
    }
    if (c->has_regs) {
        snprintf(b, sizeof b, "%08X", c->r.r[15]);
        if (y <= y_max) y = kv(pix, y, "PC", b, COL_VAL);
        if (c->pc_func[0] && y <= y_max) y = wrapped(pix, y, c->pc_func, COL_TEXT, 1, 2);
        snprintf(b, sizeof b, "%08X", c->r.r[14]);
        if (y <= y_max) y = kv(pix, y, "LR", b, COL_VAL);
        if (c->lr_func[0] && y <= y_max) y = wrapped(pix, y, c->lr_func, COL_TEXT, 1, 2);
    }
    if (c->task[0] && y <= y_max) y = kv(pix, y, "Task", c->task, COL_VAL);
    char tb[32];
    fmt_time(c->time, tb, sizeof tb, "%Y-%m-%d %H:%M:%S");
    kv(pix, y + LH <= yd ? y : yd - LH, "Time", tb, COL_VAL);
    if (dlines)
        wrapped(pix, yd, ds, dst == CD_RUNNING ? COL_VAL : dst == CD_SAVED ? RGB(120, 230, 120)
                             : dst == CD_PARTIAL ? RGB(255, 180, 80) : RGB(255, 110, 110), dlines, 0);
    if (rp) {
        text(pix, 4, yr, "Log saved:", COL_DIM, 1);
        wrapped(pix, yr + LH, rp, COL_PATH, rlines, 0);
    }
    if (secs_left >= 0) {
        snprintf(b, sizeof b, "Back to KaiOS in %d s", secs_left);
        text(pix, 4, yb, b, COL_DIM, 1);
    }
    fill(pix, 0, LCD_H - 24, LCD_W, LCD_H, COL_BAR);
    fill(pix, 0, LCD_H - 24, LCD_W, LCD_H - 23, RGB(80, 80, 90));
    if (restart) text(pix, 4, LCD_H - 20, "Restart", COL_TEXT, 1);
    text(pix, LCD_W - 4 - 4 * 8, LCD_H - 20, "Exit", COL_TEXT, 1);
}

int crash_key_action(int code, bool restart)
{
    switch (code) {
    case EKEY_SOFT_LEFT: case EKEY_NAV_CENTER: case EKEY_SEND: case EKEY_MENU_OVL:
        return restart ? 1 : 0;
    case EKEY_SOFT_RIGHT: case EKEY_END_CALL: case EKEY_PLAY_PAUSE:
        return 2;
    default: return 0;
    }
}

/* ---------------- the screen ---------------- */
static uint64_t mono_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void sleep_ms(int ms)
{
    struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };
    while (nanosleep(&ts, &ts) && errno == EINTR) { }
}

static uint16_t last_frame[LCD_W * LCD_H], screen[LCD_W * LCD_H];

static void show(const uint16_t *pix)
{
    display_t *d = display_get();
    for (int y = 0; y < LCD_H; y++) memcpy(d->pix + y * d->stride, pix + y * LCD_W, LCD_W * 2);
    display_mark_dirty(0, 0, LCD_W, LCD_H);
    display_frame_done();
}

static volatile int key_action, keys_armed;
static bool restart_ok;

/* after the choice: the bottom bar says what happens now, with the memory dump progress while it is written */
static int final_dump_state = -1;
static char final_dump_text[160];
static void final_bar(void)
{
    char ds[160], b[200];
    int st = crashdump_status(ds, sizeof ds);
    if (st == final_dump_state && !strcmp(ds, final_dump_text)) return;
    final_dump_state = st;
    snprintf(final_dump_text, sizeof final_dump_text, "%s", ds);
    fill(screen, 0, LCD_H - 24 - 2 * LH - 4, LCD_W, LCD_H, COL_BAR);
    if (st == CD_RUNNING) {
        snprintf(b, sizeof b, "%s", ds);
        text(screen, 4, LCD_H - 24 - 2 * LH, b, COL_VAL, 1);
        text(screen, 4, LCD_H - 24 - LH, "Please wait", COL_DIM, 1);
    } else if (ds[0])
        wrapped(screen, LCD_H - 24 - 2 * LH, ds, st == CD_SAVED ? RGB(120, 230, 120) : COL_VAL, 2, 0);
    text(screen, 4, LCD_H - 20, key_action == 1 ? "Restarting EL71..." : "Back to KaiOS...", COL_TEXT, 1);
    show(screen);
}

static void on_key(int code, int down)
{
    if (!down || !keys_armed || key_action) return;
    int a = crash_key_action(code, restart_ok);
    if (a) {
        key_action = a;
        LOGW("crash", "key %03x -> %s", code, a == 1 ? "Restart" : "Exit");
    }
}

static void quiet_hardware(void)
{
    if (!fb_opt_dev) return;                                 /* phone session only */
    flashled_off_now();
    int fd = open("/sys/class/leds/vibrator/activate", O_WRONLY | O_CLOEXEC);
    if (fd >= 0) { if (write(fd, "0", 1) < 0) { } close(fd); }
}

static NORETURN void screen_run(void)
{
    const int timeout_s = crash_opt_screen;
    const char *e = getenv("EL71_CRASH_RESTART");
    restart_ok = !(e && !strcmp(e, "0"));
    /* the last EL71 frame (before the crash screen covers it) */
    ipc_snapshot(last_frame);
    /* report files */
    const char *dir = report_dir();
    char base[560], png[640];
    char tb[32];
    fmt_time(ci.time, tb, sizeof tb, "%Y%m%d-%H%M%S");
    snprintf(base, sizeof base, "%s/crash-%s", dir, tb);
    snprintf(report_txt, sizeof report_txt, "%s.txt", base);
    for (int i = 2; access(report_txt, F_OK) == 0 && i < 100; i++) snprintf(report_txt, sizeof report_txt, "%s-%d.txt", base, i);
    snprintf(png, sizeof png, "%.*s.png", (int)strlen(report_txt) - 4, report_txt);
    int keep = 10;
    if ((e = getenv("EL71_CRASH_KEEP"))) keep = atoi(e) > 0 ? atoi(e) : 1;
    write_report(report_txt, png, last_frame);
    prune_reports(dir, keep);
    {   /* memory dump in the background (crashdump.h); waited for before the exit */
        char rb[640];
        snprintf(rb, sizeof rb, "%.*s", (int)strlen(report_txt) - 4, report_txt);
        crashdump_start(rb, true);
    }
    LOGW("crash", "crash screen: %s; %s or no key for %d s -> exit %d", crash_kind_title(ci.kind),
         restart_ok ? "Restart -> exit 75 (runh.sh restarts EL71), Exit" : "Exit (restart not offered)", timeout_s, ci.exit_code);
    log_flush();
    /* screen, light, keys */
    quiet_hardware();
    fb_crash_light(1);
    btpad_keys_force(true);                                  /* pad A / B even if an ELF had switched them off */
    input_poll_keys(NULL);                                   /* keys from before the crash: not a choice */
    uint64_t t0 = mono_ns(), end = t0 + (uint64_t)timeout_s * 1000000000ull;
    int shown = -2;
    char dshown[160] = "";
    for (;;) {
        uint64_t now = mono_ns();
        if (!keys_armed && now - t0 >= 300000000ull) { input_poll_keys(NULL); keys_armed = 1; }
        input_poll_keys(on_key);
        if (key_action || now >= end) break;
        int left = (int)((end - now + 999999999ull) / 1000000000ull);
        char ds[160];
        crashdump_status(ds, sizeof ds);
        if (left != shown || strcmp(ds, dshown)) {
            shown = left;
            snprintf(dshown, sizeof dshown, "%s", ds);
            crash_draw(screen, &ci, report_txt, left, restart_ok);
            show(screen);
        }
        sleep_ms(50);
    }
    int code = key_action == 1 ? EXIT_CRASH_RESTART : ci.exit_code;
    if (!key_action) LOGW("crash", "no key for %d s: exit %d (back to KaiOS)", timeout_s, code);
    /* last frame: what happens now (+ memory dump progress: the runner waits for the dump, then a partial one) */
    LOGW("crash", "crash screen done: %s, exit %d", key_action == 1 ? "Restart" : "Exit", code);
    log_flush();
    final_bar();
    int wait_s = 120;
    if ((e = getenv("EL71_CRASH_DUMP_WAIT_S"))) wait_s = atoi(e);
    crashdump_wait(wait_s * 1000, final_bar);
    final_dump_state = -1;
    final_bar();
    sleep_ms(crashdump_status(NULL, 0) == CD_NONE ? 400 : 1500);   /* let the fb thread push it; time to read it */
    runner_exit(code);
}

void crash_stop(const cpu_regs_t *r, const char *what, int exit_code)
{
    if (__atomic_exchange_n(&in_crash, 1, __ATOMIC_SEQ_CST)) {
        LOGE("crash", "second crash while handling the first (%s): exit %d", what ? what : "?", exit_code);
        runner_exit(exit_code);
    }
    crash_capture(r, what, exit_code);
    LOGE("crash", "%s | %s%s%s pc=%s lr=%s task=%s", crash_kind_title(ci.kind), ci.what,
         ci.sx_ok ? " | module " : "", ci.sx_ok ? ci.sx_module : "", ci.pc_func[0] ? ci.pc_func : "-",
         ci.lr_func[0] ? ci.lr_func : "-", ci.task[0] ? ci.task : "-");
    if (ci.sx_ok)
        LOGE("crash", "SExit code 0x%04x type %u param 0x%x module 0x%04x '%s' text '%s'", ci.sx_code, ci.sx_type,
             ci.sx_param, ci.sx_module_id, ci.sx_module, ci.sx_text);
    bool on_f = syscall(SYS_gettid) == getpid();
    if (crash_opt_screen > 0 && guest_started && on_f) screen_run();
    if (guest_started && on_f && getenv("EL71_CRASH_DUMPS")) {   /* no crash screen (PC): dump only on request */
        char tb[32], rb[600];
        fmt_time(ci.time, tb, sizeof tb, "%Y%m%d-%H%M%S");
        snprintf(rb, sizeof rb, "%s/crash-%s", report_dir(), tb);
        crashdump_start(rb, false);
    }
    runner_exit(exit_code);
}

/* ---------------- die() on thread F, hang watchdog, crash tests ---------------- */
static void on_die(const char *msg)
{
    if (in_crash || !guest_started || syscall(SYS_gettid) != getpid()) return;
    char what[220];
    snprintf(what, sizeof what, "RUNNER BUG: %s", msg);
    crash_hint(CK_RUNNER, 0, false);
    crash_stop(NULL, what, 2);
}

static volatile int test_kind, hang_pending, hang_secs;
enum { T_ABORT = 1, T_PREFETCH, T_UNDEF, T_SEXIT, T_HANG };

static cpu_regs_t *ctx_regs(void *ctx) { return (cpu_regs_t *)&((ucontext_t *)ctx)->uc_mcontext.arm_r0; }

static void on_usr1(int sig, siginfo_t *si, void *ctx)
{
    (void)sig; (void)si;
    cpu_regs_t *r = ctx_regs(ctx);
    if (in_crash) return;
    if (test_kind) {
        if (host_pc(r->r[15])) return;                       /* in host code (stub, WFI): the sender retries */
        int k = test_kind;
        test_kind = 0;
        LOGW("crash", "EL71_CRASH_TEST: guest at pc=%08x lr=%08x redirected to a %s",
             r->r[15], r->r[14], k == T_ABORT ? "data abort" : k == T_PREFETCH ? "jump to 50000000" : k == T_UNDEF ? "undefined instruction" : k == T_SEXIT ? "SExit" : "hang (IRQs masked, endless loop)");
        r->cpsr &= ~CPSR_T;
        switch (k) {
        case T_ABORT: r->r[15] = CRASH_TEST_PAGE; break;
        case T_PREFETCH: r->r[15] = 0x50000000u; break;
        case T_UNDEF: r->r[15] = CRASH_TEST_PAGE + 0x20; break;
        case T_SEXIT: r->r[15] = CRASH_TEST_PAGE + 0x40; break;
        default: vcpu.cpsr |= PSR_I; r->r[15] = CRASH_TEST_PAGE + 0x80; break;
        }
        return;
    }
    if (hang_pending) {
        hang_pending = 0;
        char what[120];
        snprintf(what, sizeof what, "no system tick for %d s (EL71 frozen; thread F %s)", hang_secs,
                 host_pc(r->r[15]) ? "in runner code" : "in guest code");
        LOGE("guest", "STOP: %s at pc=%08x", what, r->r[15]);
        log_guest_state(LOG_ERR, "guest", r);
        crash_hint(CK_HANG, 0, false);
        crash_stop(r, what, 3);
    }
}

static void *watch_thread(void *arg)
{
    int hang_s = (int)(intptr_t)arg;
    int tk = 0;
    const char *e = getenv("EL71_CRASH_TEST");
    if (e) {
        tk = !strncmp(e, "abort", 5) ? T_ABORT : !strncmp(e, "prefetch", 8) ? T_PREFETCH : !strncmp(e, "undef", 5) ? T_UNDEF
           : !strncmp(e, "sexit", 5) ? T_SEXIT : !strncmp(e, "hang", 4) ? T_HANG : 0;
        if (!tk) LOGW("crash", "EL71_CRASH_TEST=%s: unknown (abort|prefetch|undef|sexit|hang[@S])", e);
    }
    const char *at = e ? strchr(e, '@') : NULL;
    uint64_t t0 = mono_ns(), test_at = t0 + (uint64_t)(at ? atoi(at + 1) : 30) * 1000000000ull;
    uint32_t last = 0;
    int moved = 0;
    uint64_t since = t0;
    int armed = 0;
    for (;;) {
        sleep_ms(tk ? 20 : 1000);
        if (in_crash) return NULL;
        uint64_t now = mono_ns();
        if (tk && now >= test_at) {
            if (!armed) { armed = 1; test_kind = tk; }
            if (!test_kind) tk = 0;                         /* taken by thread F */
            else if (now - test_at > 10000000000ull) { LOGW("crash", "EL71_CRASH_TEST: guest never interrupted in guest code"); tk = test_kind = 0; }
            else syscall(SYS_tgkill, getpid(), getpid(), SIGUSR1);
        }
        if (hang_s <= 0) continue;
        uint32_t c;
        if (!rd32(TMD_SYSTEM_CLOCK, &c)) continue;
        if (c != last) { last = c; if (moved < 3) moved++; since = now; continue; }
        if (moved < 3 || now - since < (uint64_t)hang_s * 1000000000ull) continue;
        hang_secs = (int)((now - since) / 1000000000ull);
        LOGE("crash", "hang: TMD_System_Clock stuck at %u for %d s: stopping thread F", c, hang_secs);
        hang_pending = 1;
        syscall(SYS_tgkill, getpid(), getpid(), SIGUSR1);
        since = now;                                       /* again in hang_s if the signal did not get through */
    }
}

static void test_page(void)
{
    uint32_t *p = mem_map_anon(CRASH_TEST_PAGE, 4096, PROT_READ | PROT_WRITE | PROT_EXEC, "crash-test");
    if (!p) { LOGW("crash", "EL71_CRASH_TEST: cannot map the test page"); return; }
    p[0] = 0xE3A00205u;              /* abort: mov r0,#0x50000000 */
    p[1] = 0xE5900000u;              /*        ldr r0,[r0]        */
    p[2] = 0xEAFFFFFEu;              /*        b .                */
    p[8] = 0xEE000510u;              /* undef: mcr p5,0,r0,c0,c0,0 (no coprocessor 5) */
    p[9] = 0xEAFFFFFEu;
    p[16] = 0xE7F000F2u;             /* sexit: udf = svc 2 site (trap-site table entry below) */
    p[17] = 0xE3A00099u;             /*        mov r0,#0x99       code */
    p[18] = 0xE59F1008u;             /*        ldr r1,[pc,#8]     module info */
    p[19] = 0xE3A02002u;             /*        mov r2,#2          type */
    p[20] = 0xE3A03007u;             /*        mov r3,#7          param */
    p[21] = 0xEBFFFFFEu;             /*        bl  (SExit)        */
    p[22] = CRASH_TEST_PAGE + 0x60;  /* literal: module info */
    static const char mod[] = "\x00\x42" "crash_tes" "\xF4";   /* id 0x0042, "crash_test" (last char | 0x80) */
    memcpy((char *)p + 0x60, mod, sizeof mod - 1);
    p[32] = 0xEAFFFFFEu;             /* hang: b . */
    __builtin___clear_cache((char *)p, (char *)p + 4096);
    trap_site_t s = { .addr = CRASH_TEST_PAGE + 0x40, .orig = 0xEF000002u, .arg = 2, .imm = 2, .kind = SITE_SVC_SEXIT };
    trap_add_sites(&s, 1);
}

void crash_init(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = on_usr1;
    sa.sa_flags = SA_SIGINFO | SA_ONSTACK | SA_RESTART;
    sigemptyset(&sa.sa_mask);
    sigaddset(&sa.sa_mask, SIGRTMIN);
    sigaddset(&sa.sa_mask, SIGRTMIN + 1);
    sigaddset(&sa.sa_mask, SIGALRM);
    sigaction(SIGUSR1, &sa, NULL);
    const char *e = getenv("EL71_CRASH_SCREEN");
    if (e) crash_opt_screen = atoi(e);
    int hang_s = 60;
    if ((e = getenv("EL71_HANG_S"))) hang_s = atoi(e);
    if (g_opts.vtime) hang_s = 0;                          /* virtual time: the tick follows thread F */
    bool test = getenv("EL71_CRASH_TEST") != NULL;
    if (test) test_page();
    die_hook = on_die;
    guest_started = 1;
    if (!crash_opt_screen && !test) hang_s = 0;             /* the watchdog only where a crash screen is wanted */
    if (hang_s > 0 || test)
        if (ipc_spawn("crashwd", watch_thread, (void *)(intptr_t)hang_s)) LOGW("crash", "cannot start the watchdog");
    LOGI("crash", "crash screen %s%s, hang watchdog %s%s", crash_opt_screen ? "on, timeout " : "off",
         crash_opt_screen ? ({ static char b[16]; snprintf(b, sizeof b, "%d s", crash_opt_screen); b; }) : "",
         hang_s > 0 ? "on" : "off", test ? ", EL71_CRASH_TEST armed" : "");
}
