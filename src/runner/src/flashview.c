/* flashview.c — original view of the working copy for the flash mode + code-patch safety scan (flashview.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include "flashview.h"
#include "flash.h"
#include "log.h"

#define BLK FLASH_BLOCK_SIZE

typedef struct { uint32_t off; uint16_t len, kind; uint8_t *old, *new; } edit_t;
static edit_t *E;
static unsigned nE, maxE;
static uint8_t *ebuf;

typedef struct { trap_site_t s; uint8_t orig[4], udf[4]; unsigned n; } usite_t;   /* n = 2 (Thumb) or 4 bytes */
static usite_t *U;
static unsigned nU, capU;
static char *us_path, *log_path, *rep_path;

unsigned fv_nedits(void) { return nE; }
unsigned fv_nusersites(void) { return nU; }

static char *cat2(const char *a, const char *b)
{
    char *s = malloc(strlen(a) + strlen(b) + 1);
    strcpy(s, a);
    strcat(s, b);
    return s;
}

/* ---------------- patches.bin edits ---------------- */
static int load_edits(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { LOGE("fview", "%s: %s", path, strerror(errno)); return -1; }
    uint8_t hdr[128];
    uint32_t h[7];
    if (fread(hdr, 1, 128, f) != 128 || memcmp(hdr, "EL71PTCH", 8)) { fclose(f); LOGE("fview", "%s: not a patches.bin", path); return -1; }
    memcpy(h, hdr + 8, sizeof h);
    E = calloc(h[2] ? h[2] : 1, sizeof *E);
    nE = 0;
    for (uint32_t i = 0; i < h[2]; i++) {
        uint8_t e[8];
        if (fread(e, 1, 8, f) != 8) goto trunc;
        edit_t *x = &E[nE++];
        memcpy(&x->off, e, 4);
        x->len = e[4] | e[5] << 8;
        x->kind = e[6] | e[7] << 8;
        x->old = malloc(2u * x->len + 1);
        x->new = x->old + x->len;
        if (fread(x->old, 1, 2u * x->len, f) != 2u * x->len) goto trunc;
        long pad = (-(8 + 2 * (long)x->len)) & 3;
        if (pad && fseek(f, pad, SEEK_CUR)) goto trunc;
    }
    fclose(f);
    for (unsigned i = 0; i < nE; i++) if (E[i].len > maxE) maxE = E[i].len;
    ebuf = malloc(maxE + 1);
    for (unsigned i = 1; i < nE; i++)
        if (E[i].off < E[i - 1].off) {          /* mkimage writes them sorted; keep a sorted copy otherwise */
            for (unsigned j = i; j > 0 && E[j].off < E[j - 1].off; j--) { edit_t t = E[j]; E[j] = E[j - 1]; E[j - 1] = t; }
        }
    return 0;
trunc:
    fclose(f);
    LOGE("fview", "%s: truncated", path);
    return -1;
}

static unsigned first_edit(uint32_t off)    /* first edit whose end is > off (edits are short, sorted by start) */
{
    unsigned lo = 0, hi = nE;
    while (lo < hi) {
        unsigned m = (lo + hi) / 2;
        if (E[m].off + maxE <= off) lo = m + 1;             /* no edit is longer than maxE */
        else hi = m;
    }
    return lo;
}

/* ---------------- user sites (<work>.usersites) ---------------- */
static uint32_t arm_udf(unsigned imm16) { return 0xE7F000F0u | ((imm16 >> 4) & 0xFFF) << 8 | (imm16 & 15); }

static void usite_bytes(usite_t *u)
{
    trap_site_t *s = &u->s;
    if (s->flags & SITEF_THUMB) {
        u->n = 2;
        uint16_t o = s->orig, n = s->kind == SITE_SVC_NOP ? 0x46C0 : (uint16_t)(0xDE00 | (s->imm & 0xFF));
        memcpy(u->orig, &o, 2);
        memcpy(u->udf, &n, 2);
    } else {
        u->n = 4;
        uint32_t n = s->kind == SITE_SVC_NOP ? 0xE1A00000u : arm_udf(s->imm);
        memcpy(u->orig, &s->orig, 4);
        memcpy(u->udf, &n, 4);
    }
}

static void us_add(const trap_site_t *s)
{
    if (nU == capU) { capU = capU ? 2 * capU : 64; U = realloc(U, capU * sizeof *U); }
    U[nU].s = *s;
    usite_bytes(&U[nU]);
    nU++;
}

static void us_load(void)
{
    nU = 0;
    FILE *f = fopen(us_path, "r");
    if (!f) return;
    char l[256];
    while (fgets(l, sizeof l, f)) {
        if (l[0] == '#') continue;
        unsigned a, o, arg, imm, kind, fl;
        if (sscanf(l, "%x %x %x %x %u %u", &a, &o, &arg, &imm, &kind, &fl) != 6) continue;
        trap_site_t s = { .addr = a, .orig = o, .arg = arg, .imm = (uint16_t)imm, .kind = (uint8_t)kind, .flags = (uint8_t)fl };
        us_add(&s);
    }
    fclose(f);
}

static void us_save(void)
{
    char *tmp = cat2(us_path, ".tmp");
    FILE *f = fopen(tmp, "w");
    if (!f) { LOGE("fview", "%s: %s", tmp, strerror(errno)); free(tmp); return; }
    fprintf(f, "# el71-native: sites neutralised in code written by the flash mode (src/flashview.c)\n"
               "# addr orig arg imm kind flags   (kind/flags as tools/mkimage.py patches.bin)\n");
    for (unsigned i = 0; i < nU; i++) {
        trap_site_t *s = &U[i].s;
        fprintf(f, "%08x %08x %x %x %u %u\n", s->addr, s->orig, s->arg, s->imm, s->kind, s->flags);
    }
    fclose(f);
    if (rename(tmp, us_path)) LOGE("fview", "rename %s: %s", us_path, strerror(errno));
    free(tmp);
}

int fv_load(const char *patches_bin, const char *work)
{
    us_path = cat2(work, ".usersites");
    log_path = cat2(work, ".flashlog");
    rep_path = cat2(work, ".patchscan.txt");
    if (patches_bin && load_edits(patches_bin)) return -1;
    us_load();
    LOGI("fview", "original view: %u mkimage edits (%s), %u user sites", nE, patches_bin ? patches_bin : "-", nU);
    return 0;
}

/* ---------------- view ---------------- */
/* stored -> view for [off, off+len): buf holds the stored bytes of that range */
static void to_view(int fd, uint32_t off, uint8_t *buf, uint32_t len)
{
    uint32_t end = off + len;
    for (unsigned i = first_edit(off); i < nE && E[i].off < end; i++) {
        edit_t *e = &E[i];
        uint32_t a = e->off > off ? e->off : off, b = e->off + e->len < end ? e->off + e->len : end;
        if (a >= b) continue;
        uint8_t *cur = ebuf;
        if (a == e->off && b == e->off + e->len) memcpy(cur, buf + (a - off), e->len);
        else if (pread(fd, cur, e->len, e->off) != e->len) continue;      /* edit crosses the range: whole stored edit */
        if (!memcmp(cur, e->new, e->len)) memcpy(buf + (a - off), e->old + (a - e->off), b - a);
    }
    for (unsigned i = 0; i < nU; i++) {
        usite_t *u = &U[i];
        uint32_t so = u->s.addr - FLASH_BASE;
        if (so + u->n <= off || so >= end) continue;
        uint8_t cur[4];
        if (pread(fd, cur, u->n, so) != (ssize_t)u->n || memcmp(cur, u->udf, u->n)) continue;
        for (unsigned k = 0; k < u->n; k++)
            if (so + k >= off && so + k < end) buf[so + k - off] = u->orig[k];
    }
}

void fv_read(int fd, uint32_t off, uint8_t *buf, uint32_t len)
{
    ssize_t r = pread(fd, buf, len, off);
    if (r < 0) r = 0;
    if ((uint32_t)r < len) memset(buf + r, 0xFF, len - r);
    to_view(fd, off, buf, len);
}

static void flashlog_append(uint32_t off, uint32_t len)
{
    FILE *f = fopen(log_path, "a");
    if (!f) { LOGE("fview", "%s: %s", log_path, strerror(errno)); return; }
    fprintf(f, "%08x %x\n", FLASH_BASE + off, len);
    fclose(f);
}

int fv_program(int fd, uint32_t off, const uint8_t *data, uint32_t len)
{
    uint32_t blk = off & ~(BLK - 1);
    if (off + len > blk + BLK) return -1;
    static uint8_t old_store[BLK], view[BLK], store[BLK];
    ssize_t r = pread(fd, old_store, BLK, blk);
    if (r != (ssize_t)BLK) { LOGE("fview", "pread %08x: %s", blk, strerror(errno)); return -1; }
    memset(view, 0xFF, BLK);                          /* Chaos: block erase, then program */
    memcpy(view + (off - blk), data, len);
    memcpy(store, view, BLK);
    uint32_t end = blk + BLK;
    unsigned kept = 0, user_over = 0;
    for (unsigned i = first_edit(blk); i < nE && E[i].off < end; i++) {
        edit_t *e = &E[i];
        uint32_t a = e->off > blk ? e->off : blk, b = e->off + e->len < end ? e->off + e->len : end;
        if (a >= b) continue;
        if (!memcmp(view + (a - blk), e->old + (a - e->off), b - a)) { memcpy(store + (a - blk), e->new + (a - e->off), b - a); kept++; }
        else user_over++;
    }
    unsigned w = 0;
    for (unsigned i = 0; i < nU; i++) {
        usite_t *u = &U[i];
        uint32_t so = u->s.addr - FLASH_BASE;
        if (so < blk || so + u->n > end) { U[w++] = *u; continue; }
        if (!memcmp(view + (so - blk), u->orig, u->n)) { memcpy(store + (so - blk), u->udf, u->n); U[w++] = *u; }
        /* else: the tool wrote something else there -> the site is gone (the scan looks at the new bytes) */
    }
    bool us_changed = w != nU;
    nU = w;
    if (us_changed) us_save();
    /* changed ranges (gaps < 16 merged) -> flashlog */
    unsigned nranges = 0;
    for (uint32_t i = 0; i < BLK;) {
        if (store[i] == old_store[i]) { i++; continue; }
        uint32_t s = i, last = i;
        for (; i < BLK && i - last < 16; i++) if (store[i] != old_store[i]) last = i;
        flashlog_append(blk + s, last + 1 - s);
        nranges++;
    }
    if (nranges) {
        if (pwrite(fd, store, BLK, blk) != (ssize_t)BLK) { LOGE("fview", "pwrite %08x: %s", blk, strerror(errno)); return -1; }
        flash_host_written(blk, BLK);
    }
    LOGI("fview", "write %08x+%x (block %08x): %u changed ranges, %u runner edits kept, %u overwritten by the tool",
         FLASH_BASE + off, len, FLASH_BASE + blk, nranges, kept, user_over);
    return 0;
}

/* ---------------- safety scan ---------------- */
int fv_classify_arm(uint32_t w)
{
    uint32_t c = w >> 28;
    if (c == 0xF) return 0;
    if ((w & 0x0F000000) == 0x0F000000) return -1;
    if ((w & 0x0FBF0FFF) == 0x010F0000) return w & (1u << 22) ? SITE_EXC : SITE_MRS_CPSR;
    if ((w & 0x0FB0FFF0) == 0x0120F000 || (w & 0x0FB0F000) == 0x0320F000) {
        if (w & (1u << 22)) return SITE_EXC;
        return (w >> 16) & 7 ? SITE_MSR_CPSR : 0;
    }
    if ((w & 0x0E500000) == 0x08500000) return SITE_EXC;
    if ((w & 0x0C10F000) == 0x0010F000 && (w & 0x0F900000) != 0x01100000) {
        unsigned op = (w >> 21) & 15;
        if (op < 8 || op > 11) return SITE_EXC;
    }
    if ((w & 0x0F000010) == 0x0E000010 && ((w >> 8) & 15) >= 14) return SITE_CP;
    return 0;
}

static int svc_kind(unsigned n) { return n == 0 ? SITE_SVC_NOP : (n == 2 || n == 3) ? SITE_SVC_SEXIT : n == 4 ? SITE_SVC_4 : SITE_SVC_SWI; }

static uint8_t *img;                    /* working copy read into memory for the scan (only the ranges' blocks) */
static uint32_t img_lo, img_hi;
static uint32_t r32(uint32_t a) { uint32_t v = 0; if (a >= img_lo && a + 4 <= img_hi) memcpy(&v, img + (a - img_lo), 4); return v; }
static uint16_t r16(uint32_t a) { uint16_t v = 0; if (a >= img_lo && a + 2 <= img_hi) memcpy(&v, img + (a - img_lo), 2); return v; }
static int armish(uint32_t a) { int n = 0; for (int d = -8; d <= 8; d += 4) if (d && (r32(a + d) >> 28) == 0xE) n++; return n; }

static bool thumb_codeish(uint16_t h)
{
    if (h == 0xFFFF || h == 0x0000) return false;
    return (h >= 0xB400 && h < 0xB600) || (h >= 0xBC00 && h < 0xBE00) ||      /* push / pop */
           (h >= 0x2000 && h < 0x4000) || (h >= 0x4800 && h < 0x5000) ||      /* mov/cmp/add/sub imm, ldr literal */
           (h >= 0x6000 && h < 0xA000) || (h >= 0xF000) || (h >= 0xD000 && h < 0xDE00) || (h >= 0xE000 && h < 0xE800) ||
           (h >= 0x4000 && h < 0x4800) || h < 0x2000 || (h >= 0x5000 && h < 0x6000) ||
           (h >= 0xA000 && h < 0xB000);
}

static bool is_known(uint32_t a)
{
    if (trap_site_find(a)) return true;
    uint32_t off = a - FLASH_BASE;
    for (unsigned i = first_edit(off); i < nE && E[i].off <= off; i++)
        if (off < E[i].off + E[i].len) return true;
    for (unsigned i = 0; i < nU; i++) if (U[i].s.addr == a) return true;
    return false;
}

static unsigned scan_loops(FILE *rep, uint32_t lo, uint32_t hi, trap_site_t *out, unsigned max);

static unsigned scan_range(int fd, FILE *rep, uint32_t lo, uint32_t hi, trap_site_t *out, unsigned max)
{
    lo = (lo - 16) & ~3u;
    hi = (hi + 19) & ~3u;
    if (lo < FLASH_BASE) lo = FLASH_BASE;
    if (hi > FLASH_BASE + FLASH_SIZE) hi = FLASH_BASE + FLASH_SIZE;
    img_lo = lo - 16 < FLASH_BASE ? FLASH_BASE : lo - 16;
    img_hi = hi + 16 > FLASH_BASE + FLASH_SIZE ? FLASH_BASE + FLASH_SIZE : hi + 16;
    free(img);
    img = malloc(img_hi - img_lo);
    if (pread(fd, img, img_hi - img_lo, img_lo - FLASH_BASE) != (ssize_t)(img_hi - img_lo)) memset(img, 0xFF, img_hi - img_lo);
    return scan_loops(rep, lo, hi, out, max);
}

/* runtime patches (rtpatch.c): the same scan over bytes in memory; buf holds [buf_lo, buf_hi) */
unsigned fv_scan_mem(const uint8_t *buf, uint32_t buf_lo, uint32_t buf_hi, uint32_t lo, uint32_t hi, FILE *rep,
                     trap_site_t *out, unsigned max)
{
    uint8_t *save = img;
    uint32_t slo = img_lo, shi = img_hi;
    img = (uint8_t *)buf;
    img_lo = buf_lo;
    img_hi = buf_hi;
    lo = (lo - 16) & ~3u;
    hi = (hi + 19) & ~3u;
    if (lo < buf_lo) lo = buf_lo;
    if (hi > buf_hi) hi = buf_hi;
    static FILE *devnull;
    if (!rep && !devnull) devnull = fopen("/dev/null", "w");
    unsigned n = scan_loops(rep ? rep : devnull, lo, hi, out, max);
    img = save;
    img_lo = slo;
    img_hi = shi;
    return n;
}

/* mkimage edit (patches.bin) covering flash address a: 1 + its old / new byte and kind there, 0 none */
int fv_edit_at(uint32_t a, uint8_t *oldb, uint8_t *newb, unsigned *kind)
{
    uint32_t off = a - FLASH_BASE;
    for (unsigned i = first_edit(off); i < nE && E[i].off <= off; i++)
        if (off < E[i].off + E[i].len) {
            *oldb = E[i].old[off - E[i].off];
            *newb = E[i].new[off - E[i].off];
            *kind = E[i].kind;
            return 1;
        }
    return 0;
}

static unsigned scan_loops(FILE *rep, uint32_t lo, uint32_t hi, trap_site_t *out, unsigned max)
{
    unsigned n = 0;
    for (uint32_t a = lo; a < hi && n < max; a += 4) {
        uint32_t w = r32(a);
        int k = fv_classify_arm(w), am = armish(a);
        if (!k || am < 2 || ((w >> 28) != 0xE && am < 3) || is_known(a)) continue;
        trap_site_t s = { .addr = a, .orig = w };
        if ((w >> 28) != 0xE) s.flags |= SITEF_COND;
        if (k == -1) {
            unsigned num = w & 0xFFFFFF;
            if (num >= 0x10000) continue;              /* mkimage: svc numbers >= 0x10000 are data */
            s.kind = svc_kind(num);
            s.arg = num;
            s.imm = (s.kind != SITE_SVC_NOP && num < 0xF000 && num != 0x10) ? num : 0xF000 | s.kind;
        } else {
            s.kind = k;
            s.imm = 0xF000 | k;
        }
        out[n++] = s;
        fprintf(rep, "%08x ARM   %08x kind %u arg %x\n", a, w, s.kind, s.arg);
    }
    for (uint32_t a = lo & ~1u; a < hi && n < max; a += 2) {
        uint16_t h = r16(a);
        if ((h & 0xFF00) != 0xDF00) continue;
        uint32_t aw = a & ~3u;
        if (armish(aw) >= 3 && (r32(aw) >> 28) == 0xE) continue;       /* inside ARM code */
        uint16_t prev = r16(a - 2);
        if (prev >= 0xF000 && prev < 0xF800) continue;                  /* 2nd half of a BL */
        int good = thumb_codeish(r16(a - 4)) + thumb_codeish(prev) + thumb_codeish(r16(a + 2)) + thumb_codeish(r16(a + 4));
        if (good < 3 || is_known(a)) continue;
        unsigned num = h & 0xFF;
        trap_site_t s = { .addr = a, .orig = h, .flags = SITEF_THUMB, .kind = (uint8_t)svc_kind(num), .arg = num };
        s.imm = (s.kind != SITE_SVC_NOP && num > 1) ? num : 0;
        if (num == 0xC7) { s.flags |= SITEF_EXT; s.arg = r16(a + 2); }
        out[n++] = s;
        fprintf(rep, "%08x THUMB %04x kind %u arg %x\n", a, h, s.kind, s.arg);
    }
    return n;
}

static trap_site_t *found;
static unsigned nfound;

void fv_startup(const char *work, const char *patches_bin)
{
    if (!work) return;
    if (fv_load(patches_bin, work)) die("flash mode: cannot read %s (needed to check flashed code)", patches_bin ? patches_bin : "patches.bin");
    FILE *lf = fopen(log_path, "r");
    if (!lf) return;                                    /* nothing written by the flash mode since the last scan */
    const char *e = getenv("EL71_PATCHSCAN");
    if (e && !strcmp(e, "0")) { fclose(lf); LOGW("fview", "EL71_PATCHSCAN=0: %s NOT scanned (flashed code unchecked)", log_path); return; }
    int fd = open(work, O_RDWR | O_CLOEXEC);
    if (fd < 0) die("flash mode: %s: %s", work, strerror(errno));
    FILE *rep = fopen(rep_path, "a");
    if (!rep) rep = fopen("/dev/null", "w");
    fprintf(rep, "== scan of the ranges written in the flash mode (%s)\n", log_path);
    unsigned nr = 0, max = 4096;
    trap_site_t *buf = malloc(max * sizeof *buf);
    uint32_t a, l;
    char line[128];
    while (fgets(line, sizeof line, lf)) {
        if (sscanf(line, "%x %x", &a, &l) != 2) continue;
        if (a < FLASH_BASE || a + l > FLASH_BASE + FLASH_SIZE)
            die("flash mode: written range %08x+%x is outside the flash image: refusing to start (see %s)", a, l, log_path);
        nr++;
        unsigned n = scan_range(fd, rep, a, a + l, buf, max);
        for (unsigned i = 0; i < n; i++) {
            trap_site_t *s = &buf[i];
            usite_t u = { .s = *s };
            usite_bytes(&u);
            if (pwrite(fd, u.udf, u.n, s->addr - FLASH_BASE) != (ssize_t)u.n) die("flash mode: pwrite %08x: %s", s->addr, strerror(errno));
            us_add(s);
            nfound++;
        }
    }
    fclose(lf);
    free(buf);
    free(img);
    img = NULL;
    fdatasync(fd);
    close(fd);
    us_save();
    fprintf(rep, "== %u ranges, %u sites neutralised (total user sites %u)\n", nr, nfound, nU);
    fclose(rep);
    if (unlink(log_path)) LOGW("fview", "unlink %s: %s", log_path, strerror(errno));
    LOGW("fview", "flashed code check: %u written ranges scanned, %u svc/msr/mrs/cp15 sites neutralised (%s)", nr, nfound, rep_path);
    (void)found;
}

void fv_register_sites(void)
{
    unsigned n = 0;
    trap_site_t *t = malloc((nU ? nU : 1) * sizeof *t);
    for (unsigned i = 0; i < nU; i++) if (U[i].s.kind != SITE_SVC_NOP) t[n++] = U[i].s;
    if (n) LOGI("fview", "%u user sites (flashed code) added to the trap table -> %d", n, trap_add_sites(t, n));
    free(t);
}
