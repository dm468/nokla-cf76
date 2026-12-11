/* rtpatch.c — runtime firmware patches (VKP) from the app, applied to the working copy at start (rtpatch.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/stat.h>
#include <dirent.h>
#include "el71.h"
#include "rtpatch.h"
#include "flashview.h"
#include "trap.h"
#include "log.h"

/* ======================================================================== VKP parser
 * Syntax (siemens-mobile-hacks/node-sie-vkp docs/vkp_file_format.txt, lexer/parser):
 *   comments ; // # (to end of line), / * ... * / blocks;  #pragma enable|disable NAME (only old_equal_ff matters
 *   here; warn_*, undo are accepted and ignored);  +HEX / -HEX = offset for the following addresses (replaces the
 *   previous one, +0 resets);  ADDR: [OLD] NEW  where OLD/NEW are groups of items without whitespace (commas allowed):
 *   hex bytes "AABB" (even length; placeholder letters XYZHNMSL? -> 00, unknown byte), 0xHEX (<= 8 digits, LE,
 *   ceil(digits/2) bytes), 0nBIN (<= 32 bits, LE), 0i[+-]DEC (size by digit count: 1-3 -> 1, 5 -> 2, 8 -> 3, 10 -> 4
 *   bytes, ...; signed needs the sign), "cp1251 string" and 'UTF-16LE string' with C escapes (no NUL added; a
 *   UTF-8 file - the GitHub collection - is decoded first, so the bytes are the same as from its cp1251 original);
 *   backslash + newline = whitespace (inside a string: nothing).  OLD may be longer than NEW, never shorter.
 *   Address < A0000000: offset into the flash (A0000000 + addr).  old_equal_ff: no OLD -> OLD = FF * len(NEW). */

static const uint16_t cp1251_hi[128] = {
    0x0402, 0x0403, 0x201A, 0x0453, 0x201E, 0x2026, 0x2020, 0x2021, 0x20AC, 0x2030, 0x0409, 0x2039, 0x040A, 0x040C,
    0x040B, 0x040F, 0x0452, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x0098, 0x2122, 0x0459, 0x203A,
    0x045A, 0x045C, 0x045B, 0x045F, 0x00A0, 0x040E, 0x045E, 0x0408, 0x00A4, 0x0490, 0x00A6, 0x00A7, 0x0401, 0x00A9,
    0x0404, 0x00AB, 0x00AC, 0x00AD, 0x00AE, 0x0407, 0x00B0, 0x00B1, 0x0406, 0x0456, 0x0491, 0x00B5, 0x00B6, 0x00B7,
    0x0451, 0x2116, 0x0454, 0x00BB, 0x0458, 0x0405, 0x0455, 0x0457,
    0x0410, 0x0411, 0x0412, 0x0413, 0x0414, 0x0415, 0x0416, 0x0417, 0x0418, 0x0419, 0x041A, 0x041B, 0x041C, 0x041D,
    0x041E, 0x041F, 0x0420, 0x0421, 0x0422, 0x0423, 0x0424, 0x0425, 0x0426, 0x0427, 0x0428, 0x0429, 0x042A, 0x042B,
    0x042C, 0x042D, 0x042E, 0x042F, 0x0430, 0x0431, 0x0432, 0x0433, 0x0434, 0x0435, 0x0436, 0x0437, 0x0438, 0x0439,
    0x043A, 0x043B, 0x043C, 0x043D, 0x043E, 0x043F, 0x0440, 0x0441, 0x0442, 0x0443, 0x0444, 0x0445, 0x0446, 0x0447,
    0x0448, 0x0449, 0x044A, 0x044B, 0x044C, 0x044D, 0x044E, 0x044F,
};

typedef struct { uint8_t *b, *m; uint32_t n, cap; unsigned ph; } buf_t;

static void bput(buf_t *x, uint8_t v, uint8_t mask)
{
    if (x->n == x->cap) {
        x->cap = x->cap ? 2 * x->cap : 64;
        x->b = realloc(x->b, x->cap);
        x->m = realloc(x->m, x->cap);
    }
    x->b[x->n] = v;
    x->m[x->n++] = mask;
    if (!mask) x->ph++;
}

typedef struct { const char *p, *e; int line; vkp_t *v; bool utf8; } lex_t;

#define PERR(L, ...) do { snprintf((L)->v->err, sizeof (L)->v->err, "line %d: ", (L)->line); \
    size_t o_ = strlen((L)->v->err); snprintf((L)->v->err + o_, sizeof (L)->v->err - o_, __VA_ARGS__); return -1; } while (0)

static int hexv(int c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
static bool is_ph(int c) { return c && strchr("XxYyZzHhNnMSL?", c) != NULL; }
static bool is_ws(int c) { return c == ' ' || c == '\t'; }
static bool at_comment(const lex_t *L)
{
    const char *p = L->p;
    return p < L->e && (*p == ';' || *p == '#' || (p + 1 < L->e && p[0] == '/' && (p[1] == '/' || p[1] == '*')));
}
static bool at_eol(const lex_t *L) { return L->p >= L->e || *L->p == '\n' || *L->p == '\r'; }

/* skip spaces and backslash-newline continuations; returns true if anything was skipped */
static bool skip_ws(lex_t *L)
{
    const char *s = L->p;
    for (;;) {
        while (L->p < L->e && is_ws(*L->p)) L->p++;
        if (L->p < L->e && *L->p == '\\') {
            const char *q = L->p + 1;
            while (q < L->e && is_ws(*q)) q++;
            if (q < L->e && (*q == '\n' || *q == '\r')) {
                if (*q == '\r' && q + 1 < L->e && q[1] == '\n') q++;
                L->p = q + 1;
                L->line++;
                continue;
            }
        }
        break;
    }
    return L->p != s;
}

static int put_le(buf_t *x, uint64_t v, unsigned n, uint8_t mask)
{
    for (unsigned i = 0; i < n; i++) bput(x, (uint8_t)(v >> (8 * i)), mask);
    return 0;
}

/* one string literal at L->p (quote q) */
static int lex_string(lex_t *L, buf_t *x)
{
    char q = *L->p++;
    bool wide = q == '\'';
    while (L->p < L->e && *L->p != q) {
        unsigned c = (uint8_t)*L->p++;
        uint32_t cp;
        if (c == '\n') PERR(L, "newline in a string");
        if (c == '\\') {
            if (L->p >= L->e) PERR(L, "unfinished string");
            unsigned d = (uint8_t)*L->p++;
            const char *esc = "a\ab\bt\tr\rn\nv\vf\fe\033\\\\//**\"\"''``  ";
            const char *f = NULL;
            for (const char *t = esc; *t; t += 2) if ((unsigned)(uint8_t)*t == d) { f = t; break; }
            if (d == '\n' || d == '\r') {                  /* continuation inside the string */
                if (d == '\r' && L->p < L->e && *L->p == '\n') L->p++;
                L->line++;
                continue;
            } else if (f) cp = (uint8_t)f[1];
            else if (d >= '0' && d <= '7') {
                cp = d - '0';
                for (int k = 0; k < 2 && L->p < L->e && *L->p >= '0' && *L->p <= '7'; k++) cp = cp * 8 + (*L->p++ - '0');
                if (cp > 0xFF) PERR(L, "octal escape > 0xFF");
            } else if (d == 'x') {
                cp = 0;
                int k = 0;
                for (; k < 2 && L->p < L->e && hexv(*L->p) >= 0; k++) cp = cp * 16 + hexv(*L->p++);
                if (!k) PERR(L, "bad \\x escape");
                if (wide) { bput(x, (uint8_t)cp, 0xFF); bput(x, 0, 0xFF); continue; }
                if (cp > 0x7F) PERR(L, "\\x escape > 0x7F in a \"string\"");
            } else if (d == 'u' && wide) {
                cp = 0;
                for (int k = 0; k < 4; k++) {
                    if (L->p >= L->e || hexv(*L->p) < 0) PERR(L, "bad \\u escape");
                    cp = cp * 16 + hexv(*L->p++);
                }
            } else PERR(L, "unknown escape \\%c", d);
            if (wide) { put_le(x, cp, 2, 0xFF); continue; }
            bput(x, (uint8_t)cp, 0xFF);
            continue;
        }
        if (L->utf8 && c >= 0x80) {             /* UTF-8 file (the GitHub copies): decode, then encode as below */
            int extra = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : 1;
            uint32_t u = c & (0x3F >> extra);
            for (int k = 0; k < extra && L->p < L->e; k++) u = u << 6 | ((uint8_t)*L->p++ & 0x3F);
            if (wide) { put_le(x, u, 2, 0xFF); continue; }
            int b = -1;
            if (u < 0x80) b = (int)u;
            for (int k = 0; k < 128 && b < 0; k++) if (cp1251_hi[k] == u) b = 0x80 + k;
            if (b < 0) PERR(L, "character U+%04X has no cp1251 code", u);
            bput(x, (uint8_t)b, 0xFF);
            continue;
        }
        if (wide) put_le(x, c < 0x80 ? c : cp1251_hi[c - 0x80], 2, 0xFF);
        else bput(x, (uint8_t)c, 0xFF);
    }
    if (L->p >= L->e) PERR(L, "unfinished string");
    L->p++;
    return 0;
}

/* a number / hex chunk [s, e) without commas */
static int lex_chunk(lex_t *L, const char *s, const char *e, buf_t *x)
{
    size_t n = e - s;
    if (n >= 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        uint64_t v = 0;
        size_t d = n - 2;
        if (!d || d > 8) PERR(L, "bad hex number %.*s", (int)n, s);
        for (size_t i = 2; i < n; i++) {
            if (hexv(s[i]) < 0) PERR(L, "bad hex number %.*s", (int)n, s);
            v = v * 16 + hexv(s[i]);
        }
        return put_le(x, v, (unsigned)((d + 1) / 2), 0xFF);
    }
    if (n >= 2 && s[0] == '0' && (s[1] == 'n' || s[1] == 'N')) {
        uint64_t v = 0;
        size_t d = n - 2;
        if (!d || d > 32) PERR(L, "bad binary number %.*s", (int)n, s);
        for (size_t i = 2; i < n; i++) {
            if (s[i] != '0' && s[i] != '1') PERR(L, "bad binary number %.*s", (int)n, s);
            v = v * 2 + (s[i] - '0');
        }
        return put_le(x, v, (unsigned)((d + 7) / 8), 0xFF);
    }
    if (n >= 2 && s[0] == '0' && (s[1] == 'i' || s[1] == 'I')) {
        const char *q = s + 2;
        int sign = 0;
        if (q < e && (*q == '+' || *q == '-')) sign = *q++ == '-' ? -1 : 1;
        size_t d = e - q;
        bool ph = false;
        uint64_t v = 0;
        for (const char *t = q; t < e; t++) {
            if (*t >= '0' && *t <= '9') v = v * 10 + (*t - '0');
            else if (strchr("xyz?XYZ", *t)) ph = true;
            else PERR(L, "bad decimal number %.*s", (int)n, s);
        }
        static const unsigned digits[] = { 3, 5, 8, 10, 13, 15, 17, 20 };
        unsigned bytes = 0;
        for (unsigned k = 0; k < 8; k++) if (d <= digits[k] && (k == 0 || d == digits[k])) { bytes = k + 1; break; }
        if (!d || !bytes) PERR(L, "wrong number of digits in %.*s (use leading zeroes)", (int)n, s);
        if (bytes < 8) {
            uint64_t lim = sign ? (1ull << (8 * bytes - 1)) - (sign > 0) : (1ull << (8 * bytes)) - 1;
            if (v > lim) PERR(L, "%.*s exceeds the range of %u bytes", (int)n, s, bytes);
        }
        if (sign < 0) v = (uint64_t)(-(int64_t)v);
        return put_le(x, v, bytes, ph ? 0 : 0xFF);
    }
    if (n & 1) PERR(L, "hex data %.*s must be even length", (int)n, s);
    for (size_t i = 0; i < n; i += 2) {
        int a = hexv(s[i]), b = hexv(s[i + 1]);
        if (a >= 0 && b >= 0) bput(x, (uint8_t)(a * 16 + b), 0xFF);
        else if ((a >= 0 || is_ph(s[i])) && (b >= 0 || is_ph(s[i + 1]))) bput(x, 0, 0);
        else PERR(L, "bad data %.*s", (int)n, s);
    }
    return 0;
}

/* one data group: items without whitespace between them */
static int lex_group(lex_t *L, buf_t *x)
{
    while (L->p < L->e && !is_ws(*L->p) && !at_eol(L) && !(*L->p == '\\' && L->p + 1 <= L->e)) {
        if (*L->p == ';' || (L->p + 1 < L->e && L->p[0] == '/' && (L->p[1] == '/' || L->p[1] == '*'))) break;
        if (*L->p == ',') { L->p++; continue; }
        if (*L->p == '"' || *L->p == '\'') {
            if (lex_string(L, x)) return -1;
            continue;
        }
        const char *s = L->p;
        while (L->p < L->e && !is_ws(*L->p) && !at_eol(L) && *L->p != ',' && *L->p != '"' && *L->p != '\'' &&
               *L->p != ';' && *L->p != '\\' && !(L->p[0] == '/' && L->p + 1 < L->e && (L->p[1] == '/' || L->p[1] == '*')))
            L->p++;
        if (lex_chunk(L, s, L->p, x)) return -1;
    }
    return 0;
}

static void skip_line(lex_t *L) { while (L->p < L->e && *L->p != '\n') L->p++; }

void vkp_free(vkp_t *v)
{
    for (unsigned i = 0; i < v->n; i++) { free(v->r[i].nw); free(v->r[i].old); free(v->r[i].omask); }
    free(v->r);
    v->r = NULL;
    v->n = v->cap = 0;
}

int vkp_parse(const char *text, size_t len, vkp_t *v)
{
    memset(v, 0, sizeof *v);
    lex_t L = { text, text + len, 1, v, false };
    /* encoding: the GitHub collection is UTF-8, older copies cp1251; strings are cp1251 / UTF-16 in the firmware */
    {
        size_t i = 0;
        bool hi = false, ok = true;
        while (i < len && ok) {
            uint8_t c = (uint8_t)text[i];
            int extra = c < 0x80 ? 0 : (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : -1;
            if (extra < 0 || (c >= 0x80 && c < 0xC2)) { ok = false; break; }
            if (extra) hi = true;
            for (int k = 1; k <= extra; k++) if (i + k >= len || ((uint8_t)text[i + k] & 0xC0) != 0x80) ok = false;
            i += 1 + extra;
        }
        L.utf8 = ok && hi;
    }
    int64_t off = 0;
    bool old_ff = false;
    while (L.p < L.e) {
        skip_ws(&L);
        if (L.p >= L.e) break;
        char c = *L.p;
        if (c == '\n') { L.p++; L.line++; continue; }
        if (c == '\r') { L.p++; continue; }
        if (c == '/' && L.p + 1 < L.e && L.p[1] == '*') {
            const char *q = L.p + 2;
            while (q + 1 < L.e && !(q[0] == '*' && q[1] == '/')) { if (*q == '\n') L.line++; q++; }
            L.p = q + 1 < L.e ? q + 2 : L.e;
            continue;
        }
        if (c == '#' && (size_t)(L.e - L.p) >= 7 && !strncmp(L.p, "#pragma", 7)) {
            char w1[16] = "", w2[40] = "";
            const char *q = L.p + 7;
            char line[96];
            size_t k = 0;
            while (q < L.e && *q != '\n' && *q != '\r' && k < sizeof line - 1) line[k++] = *q++;
            line[k] = 0;
            if (sscanf(line, "%15s %39s", w1, w2) != 2 || (strcmp(w1, "enable") && strcmp(w1, "disable")))
                PERR(&L, "invalid #pragma");
            if (!strcmp(w2, "old_equal_ff")) old_ff = !strcmp(w1, "enable");
            else if (strcmp(w2, "warn_no_old_on_apply") && strcmp(w2, "warn_if_new_exist_on_apply") &&
                     strcmp(w2, "warn_if_old_exist_on_undo") && strcmp(w2, "undo"))
                PERR(&L, "invalid #pragma %s", w2);
            skip_line(&L);
            continue;
        }
        if (at_comment(&L)) { skip_line(&L); continue; }
        if ((c == '+' || c == '-') && L.p + 1 < L.e) {
            const char *q = L.p + 1;
            if (q + 1 < L.e && q[0] == '0' && (q[1] == 'x' || q[1] == 'X')) q += 2;
            uint64_t a = 0;
            int d = 0;
            for (; q < L.e && hexv(*q) >= 0; q++, d++) a = a * 16 + hexv(*q);
            if (!d || d > 8) PERR(&L, "bad offset");
            off = c == '-' ? -(int64_t)a : (int64_t)a;
            L.p = q;
            skip_ws(&L);
            if (!at_eol(&L) && !at_comment(&L)) PERR(&L, "garbage after the offset");
            skip_line(&L);
            continue;
        }
        /* record */
        const char *q = L.p;
        if (q + 1 < L.e && q[0] == '0' && (q[1] == 'x' || q[1] == 'X')) q += 2;
        uint64_t a = 0;
        int d = 0;
        for (; q < L.e && hexv(*q) >= 0; q++, d++) a = a * 16 + hexv(*q);
        if (!d || d > 8 || q >= L.e || *q != ':') PERR(&L, "unknown syntax");
        L.p = q + 1;
        int line = L.line;
        buf_t g[2] = { { 0 } };
        int ng = 0;
        for (;;) {
            skip_ws(&L);
            if (at_eol(&L) || at_comment(&L)) break;
            if (ng == 2) { free(g[0].b); free(g[0].m); free(g[1].b); free(g[1].m); PERR(&L, "more than two data groups"); }
            if (lex_group(&L, &g[ng])) { free(g[0].b); free(g[0].m); free(g[1].b); free(g[1].m); return -1; }
            if (!g[ng].n) { free(g[0].b); free(g[0].m); free(g[1].b); free(g[1].m); PERR(&L, "bad data"); }
            ng++;
        }
        if (!ng) PERR(&L, "record without data");
        uint32_t abs_a = (uint32_t)((uint64_t)a + (uint64_t)off);    /* 32-bit wrap, as V_Klay */
        if (abs_a < FLASH_SIZE) abs_a += FLASH_BASE;
        if (v->n == v->cap) { v->cap = v->cap ? 2 * v->cap : 32; v->r = realloc(v->r, v->cap * sizeof *v->r); }
        vkp_rec_t *r = &v->r[v->n++];
        memset(r, 0, sizeof *r);
        r->addr = abs_a;
        r->line = line;
        buf_t *nw = &g[ng - 1];
        r->nw = nw->b;
        r->nnew = nw->n;
        free(nw->m);
        v->ph_new += nw->ph;
        if (ng == 2) {
            r->old = g[0].b;
            r->omask = g[0].m;
            r->nold = g[0].n;
            if (r->nold < r->nnew) PERR(&L, "old data (%u bytes) is shorter than new data (%u bytes)", r->nold, r->nnew);
        } else if (old_ff) {
            r->nold = r->nnew;
            r->old = malloc(r->nold);
            r->omask = malloc(r->nold);
            memset(r->old, 0xFF, r->nold);
            memset(r->omask, 0xFF, r->nold);
        }
    }
    return 0;
}

/* ======================================================================== flash pages
 * The flash is seen through 4 KB pages loaded on demand: file = as read, base = after the journal undo (what the
 * image has without runtime patches), cur = with this start's patches. */
#define PG 4096u
#define NPG (FLASH_SIZE / PG)
static uint8_t *pg_file[NPG], *pg_base[NPG], *pg_cur[NPG];
static int src_fd = -1;
static uint8_t *src_mem;

static void pg_load(unsigned i)
{
    if (pg_cur[i]) return;
    uint8_t *p = malloc(3 * PG);
    if (src_mem) memcpy(p, src_mem + (size_t)i * PG, PG);
    else if (pread(src_fd, p, PG, (off_t)i * PG) != (ssize_t)PG) memset(p, 0xFF, PG);
    memcpy(p + PG, p, PG);
    memcpy(p + 2 * PG, p, PG);
    pg_file[i] = p;
    pg_base[i] = p + PG;
    pg_cur[i] = p + 2 * PG;
}
static inline uint8_t *cur_at(uint32_t a) { uint32_t o = a - FLASH_BASE; pg_load(o / PG); return &pg_cur[o / PG][o % PG]; }
static inline uint8_t base_at(uint32_t a) { uint32_t o = a - FLASH_BASE; pg_load(o / PG); return pg_base[o / PG][o % PG]; }
static inline uint8_t file_at(uint32_t a) { uint32_t o = a - FLASH_BASE; pg_load(o / PG); return pg_file[o / PG][o % PG]; }
static inline bool in_flash(uint32_t a, uint32_t n) { return a >= FLASH_BASE && a - FLASH_BASE + (uint64_t)n <= FLASH_SIZE; }

static void pg_free_all(void)
{
    for (unsigned i = 0; i < NPG; i++) if (pg_file[i]) { free(pg_file[i]); pg_file[i] = pg_base[i] = pg_cur[i] = NULL; }
}

/* ======================================================================== rules */
static bool area_ok(uint32_t a)
{
    return (a >= 0xA0060000u && a < 0xA007F000u) || (a >= 0xA0081000u && a < 0xA2040000u);
}

/* HLE'd function bodies (img/native-ranges.tsv, tools/rtp-native.py): "lo hi name" */
typedef struct { uint32_t lo, hi; char name[24]; } range_t;
static range_t *NR;
static unsigned nNR;

static void native_load(const char *image)
{
    if (!image || NR) return;
    char path[1024];
    const char *sl = strrchr(image, '/');
    snprintf(path, sizeof path, "%.*snative-ranges.tsv", sl ? (int)(sl - image + 1) : 0, image);
    FILE *f = fopen(path, "r");
    if (!f) return;
    char l[256];
    unsigned cap = 0;
    while (fgets(l, sizeof l, f)) {
        range_t r = { 0 };
        if (l[0] == '#' || sscanf(l, "%x %x %23s", &r.lo, &r.hi, r.name) != 3) continue;
        if (nNR == cap) { cap = cap ? 2 * cap : 128; NR = realloc(NR, cap * sizeof *NR); }
        NR[nNR++] = r;
    }
    fclose(f);
}
static const range_t *native_at(uint32_t a)       /* rtp-native.py writes them sorted, not overlapping */
{
    unsigned lo = 0, hi = nNR;
    while (lo < hi) {
        unsigned m = (lo + hi) / 2;
        if (a < NR[m].lo) hi = m;
        else if (a >= NR[m].hi) lo = m + 1;
        else return &NR[m];
    }
    return NULL;
}

/* claimed byte ranges of the patches applied in this run */
typedef struct { uint32_t lo, hi; int who; } claim_t;
static claim_t *CL;
static unsigned nCL, capCL;
static int claimed_by(uint32_t lo, uint32_t hi)
{
    for (unsigned i = 0; i < nCL; i++) if (lo < CL[i].hi && CL[i].lo < hi) return CL[i].who;
    return -1;
}
static void claim(uint32_t lo, uint32_t hi, int who)
{
    if (nCL == capCL) { capCL = capCL ? 2 * capCL : 256; CL = realloc(CL, capCL * sizeof *CL); }
    CL[nCL++] = (claim_t){ lo, hi, who };
}

/* undo log of one patch's in-memory writes */
typedef struct { uint32_t a; uint8_t v; } ulog_t;
static ulog_t *UL;
static size_t nUL, capUL;
static void wr(uint32_t a, uint8_t v)
{
    uint8_t *p = cur_at(a);
    if (*p == v) return;
    if (nUL == capUL) { capUL = capUL ? 2 * capUL : 4096; UL = realloc(UL, capUL * sizeof *UL); }
    UL[nUL++] = (ulog_t){ a, *p };
    *p = v;
}
static void rollback(void) { while (nUL) { nUL--; *cur_at(UL[nUL].a) = UL[nUL].v; } }

/* census sites of this run */
static trap_site_t *ST;
static unsigned nST, capST;
unsigned rtp_nsites(void) { return nST; }

static char **names;            /* display names of the patches in this run (for "conflicts with") */
static unsigned nnames;

static int cmpu(const void *x, const void *y) { uint32_t a = *(const uint32_t *)x, b = *(const uint32_t *)y; return a < b ? -1 : a > b; }

static const char *basename_of(const char *p) { const char *s = strrchr(p, '/'); return s ? s + 1 : p; }

/* ======================================================================== census
 * New code in a patch may hold svc (swilib calls) and privileged instructions; they must become nop / udf trap
 * sites like mkimage does for the image.  Like mkimage descend(): recursive descent through the bytes the patch
 * changed, from entries the patch itself creates (B/BL/BLX, Thumb BL pairs and pointer words in the changed bytes
 * of small in-place edits (<= 64 bytes) that land in the patch's new code = bytes that were FF; swilib table
 * entries pointing there; literals of reached code that point at a function prologue).  Data (fonts, pictures, strings) is never reached, so it is not touched.
 * (The window heuristic of flashview.c is not used: on fonts / pictures it finds hundreds of false "svc".) */
typedef struct { uint32_t lo, hi; bool area; uint8_t *mark; } crange_t;     /* mark: 1 Thumb, 2 ARM insn, 4 data */
static crange_t *CR;
static unsigned nCR;

static int cr_find(uint32_t a)
{
    unsigned lo = 0, hi = nCR;
    while (lo < hi) {
        unsigned m = (lo + hi) / 2;
        if (a < CR[m].lo) hi = m;
        else if (a >= CR[m].hi) lo = m + 1;
        else return (int)m;
    }
    return -1;
}
static bool cr_area(uint32_t a) { int i = cr_find(a); return i >= 0 && CR[i].area; }
static uint8_t *cr_mark(uint32_t a) { int i = cr_find(a); return i >= 0 ? &CR[i].mark[a - CR[i].lo] : NULL; }
static uint32_t c32(uint32_t a) { if (!in_flash(a, 4)) return 0; uint32_t v = 0; for (int k = 0; k < 4; k++) v |= (uint32_t)*cur_at(a + k) << (8 * k); return v; }
static uint16_t c16(uint32_t a) { if (!in_flash(a, 2)) return 0; return (uint16_t)(*cur_at(a) | *cur_at(a + 1) << 8); }
static int32_t sx(uint32_t v, int bits) { return (v & (1u << (bits - 1))) ? (int32_t)(v - (1u << bits)) : (int32_t)v; }

typedef struct { uint32_t a; bool t; } seed_t;
static seed_t *WK;
static size_t nWK, capWK;
static void push(uint32_t a, bool t)
{
    if (nWK == capWK) { capWK = capWK ? 2 * capWK : 256; WK = realloc(WK, capWK * sizeof *WK); }
    WK[nWK++] = (seed_t){ a, t };
}
static void mark_data(uint32_t a) { uint8_t *m = cr_mark(a); if (m) *m |= 4; }

static void walk(void)
{
    while (nWK) {
        seed_t s = WK[--nWK];
        uint32_t a = s.a;
        bool thumb = s.t;
        for (;;) {
            uint8_t *m = cr_mark(a);
            if (!m || (*m & 7) || (!thumb && (a & 3))) break;
            if (thumb) {
                uint16_t h = c16(a), n = c16(a + 2);
                if (h >= 0xF000 && h < 0xF800) {
                    if (!(n >= 0xF800 || (n >= 0xE800 && n < 0xF000 && !(n & 1)))) break;
                    uint32_t t = a + 4 + sx(((h & 0x7FFu) << 12) | ((n & 0x7FFu) << 1), 23);
                    *m |= 1;
                    if (n >= 0xF800) push(t, true); else push(t & ~3u, false);
                    a += 4;
                    continue;
                }
                if (h >= 0xE800 || (h >= 0xDE00 && h < 0xDF00) || (h >= 0xB100 && h < 0xB400) || (h >= 0xB600 && h < 0xBC00) ||
                    (h >= 0xBE00 && h < 0xC000) || (h >= 0x4400 && h < 0x4700 && !(h & 0xC0)) || (h >= 0x4700 && h < 0x4800 && (h & 7)))
                    break;                                          /* not ARMv5T Thumb: data */
                *m |= 1;
                if (h >= 0x4800 && h < 0x5000) { uint32_t la = ((a + 4) & ~3u) + (h & 0xFFu) * 4; mark_data(la); mark_data(la + 2); }
                if (h >= 0xE000 && h < 0xE800) { push(a + 4 + (sx(h & 0x7FFu, 11) << 1), true); break; }
                if (h >= 0xD000 && h < 0xDE00) push(a + 4 + (sx(h & 0xFFu, 8) << 1), true);
                if (h >= 0x4700 && h < 0x4780) { if (h == 0x4778) push((a + 4) & ~3u, false); break; }
                if (h >= 0xBD00 && h < 0xBE00) break;
                if (h >= 0x4400 && h < 0x4700 && (h & 0x87) == 0x87 && ((h >> 8) == 0x44 || (h >> 8) == 0x46)) break;
                if (h == 0xDFC7) { mark_data(a + 2); a += 4; continue; }
                a += 2;
            } else {
                uint32_t w = c32(a), c = w >> 28;
                *m |= 2;
                if (c == 0xF) {
                    if (((w >> 25) & 7) == 5) { push(a + 8 + (sx(w & 0xFFFFFFu, 24) << 2) + ((w >> 23) & 2), true); a += 4; continue; }
                    *m &= ~2;
                    break;
                }
                if (((w >> 25) & 7) == 5) {
                    push(a + 8 + (sx(w & 0xFFFFFFu, 24) << 2), false);
                    if (!((w >> 24) & 1) && c == 0xE) break;
                } else if ((w & 0x0FFFFFD0u) == 0x012FFF10u) {
                    if (!(w & 0x20) && c == 0xE) break;
                } else if ((w & 0x0F7F0000u) == 0x051F0000u) {
                    uint32_t off = w & 0xFFF, la = a + 8 + ((w & (1u << 23)) ? off : -off);
                    mark_data(la);
                    if (((w >> 12) & 15) == 15) {
                        uint32_t t = c32(la);
                        push(t & ~1u, t & 1);
                        if (c == 0xE) break;
                    }
                } else if ((w & 0x0C10F000u) == 0x0410F000u || (w & 0x0E108000u) == 0x08108000u) {
                    if (c == 0xE) break;
                } else if ((w & 0x0C00F000u) == 0x0000F000u && (w & 0x0F900000u) != 0x01000000u) {
                    if (c == 0xE) break;
                }
                a += 4;
            }
        }
    }
}

static unsigned add_site(int idx, uint32_t a, bool thumb, uint32_t orig, uint32_t num, bool svc, int kind)
{
    trap_site_t x = { .addr = a, .orig = orig, .flags = SITEF_PATCHSCAN };
    if (thumb) {
        x.flags |= SITEF_THUMB;
        x.kind = (uint8_t)(num == 0 ? SITE_SVC_NOP : (num == 2 || num == 3) ? SITE_SVC_SEXIT : num == 4 ? SITE_SVC_4 : SITE_SVC_SWI);
        x.arg = num;
        x.imm = (x.kind != SITE_SVC_NOP && num > 1) ? (uint16_t)num : 0;
        if (num == 0xC7) { x.flags |= SITEF_EXT; x.arg = c16(a + 2); }
    } else {
        if ((orig >> 28) != 0xE) x.flags |= SITEF_COND;
        if (svc) {
            x.kind = (uint8_t)(num == 0 ? SITE_SVC_NOP : (num == 2 || num == 3) ? SITE_SVC_SEXIT : num == 4 ? SITE_SVC_4 : SITE_SVC_SWI);
            x.arg = num;
            x.imm = (uint16_t)((x.kind != SITE_SVC_NOP && num < 0xF000 && num != 0x10) ? num : 0xF000u | x.kind);
        } else {
            x.kind = (uint8_t)kind;
            x.imm = (uint16_t)(0xF000u | kind);
        }
    }
    unsigned w = thumb ? 2 : 4;
    uint32_t nw = thumb ? (x.kind == SITE_SVC_NOP ? 0x46C0u : (0xDE00u | (x.imm & 0xFF)))
                        : (x.kind == SITE_SVC_NOP ? 0xE1A00000u : (0xE7F000F0u | ((x.imm >> 4) & 0xFFFu) << 8 | (x.imm & 15u)));
    for (unsigned b = 0; b < w; b++) wr(a + b, (uint8_t)(nw >> (8 * b)));
    if (x.kind != SITE_SVC_NOP) {
        if (nST == capST) { capST = capST ? 2 * capST : 64; ST = realloc(ST, capST * sizeof *ST); }
        ST[nST++] = x;
    }
    LOGI("rtpatch", "%s: %s %0*x at %08X -> %s", basename_of(names[idx]), thumb ? "THUMB" : "ARM", thumb ? 4 : 8, orig, a,
         x.kind == SITE_SVC_NOP ? "nop" : "udf (trap site)");
    return 1;
}

static unsigned census(int idx, unsigned *nbytes)
{
    /* changed bytes -> ranges (gaps < 16 merged, word-aligned) */
    uint32_t *ch = malloc((nUL ? nUL : 1) * sizeof *ch);
    size_t nch = 0;
    for (size_t j = 0; j < nUL; j++) if (*cur_at(UL[j].a) != base_at(UL[j].a)) ch[nch++] = UL[j].a;
    qsort(ch, nch, sizeof *ch, cmpu);
    *nbytes = 0;
    nCR = 0;
    unsigned capCR = 0;
    for (size_t j = 0; j < nch;) {
        uint32_t lo = ch[j], hi = ch[j] + 1;
        bool area = true;
        size_t k = j;
        for (; k < nch && (k == j || ch[k] - hi < 16); k++) {
            if (k == j || ch[k] != ch[k - 1]) { (*nbytes)++; if (base_at(ch[k]) != 0xFF) area = false; }
            if (ch[k] >= hi) hi = ch[k] + 1;
        }
        j = k;
        lo &= ~3u;
        hi = (hi + 3) & ~3u;
        if (nCR && lo < CR[nCR - 1].hi) { CR[nCR - 1].hi = hi; CR[nCR - 1].area = CR[nCR - 1].area && area; continue; }
        if (nCR == capCR) { capCR = capCR ? 2 * capCR : 64; CR = realloc(CR, capCR * sizeof *CR); }
        CR[nCR++] = (crange_t){ lo, hi, area, NULL };
    }
    free(ch);
    for (unsigned i = 0; i < nCR; i++) CR[i].mark = calloc(1, CR[i].hi - CR[i].lo);
    /* seeds */
    nWK = 0;
    for (unsigned i = 0; i < 0x1000; i++) {                 /* swilib table entries into the new code */
        uint32_t v = c32(0xA0074000u + 4 * i);
        if (cr_area(v & ~1u) && c32(0xA0074000u + 4 * i) != (uint32_t)(base_at(0xA0074000u + 4 * i) | base_at(0xA0074001u + 4 * i) << 8 |
            base_at(0xA0074002u + 4 * i) << 16 | (uint32_t)base_at(0xA0074003u + 4 * i) << 24))
            push(v & ~1u, v & 1);
    }
    for (unsigned i = 0; i < nCR; i++) {
        /* hooks are small edits of existing code; a large in-place range is data (font, picture, text) */
        if (CR[i].area || CR[i].hi - CR[i].lo > 64) continue;
        for (uint32_t a = CR[i].lo; a < CR[i].hi; a += 4) {
            uint32_t v = c32(a);
            if (cr_area(v & ~1u) && ((v & 1) || (c32(v & ~3u) >> 28) == 0xE)) push(v & ~1u, v & 1);
            if (((v >> 24) & 0x0E) == 0x0A && (v >> 28) != 0xF) {
                uint32_t t = a + 8 + (sx(v & 0xFFFFFFu, 24) << 2);
                if (cr_area(t)) push(t, false);
            }
        }
        for (uint32_t a = CR[i].lo; a < CR[i].hi; a += 2) {
            uint16_t h = c16(a), n = c16(a + 2);
            if (h >= 0xF000 && h < 0xF800 && (n >= 0xF800 || (n >= 0xE800 && n < 0xF000))) {
                uint32_t t = a + 4 + sx(((h & 0x7FFu) << 12) | ((n & 0x7FFu) << 1), 23);
                bool th = n >= 0xF800;
                if (!th) t &= ~3u;
                if (cr_area(t)) push(t, th);
            }
        }
    }
    /* walk; then literals of reached code / pointer words in the new code that point at a prologue */
    for (int round = 0; round < 8; round++) {
        walk();
        for (unsigned i = 0; i < nCR; i++)
            for (uint32_t a = CR[i].lo; a < CR[i].hi; a += 4) {
                uint8_t mk = CR[i].mark[a - CR[i].lo];
                bool lit = (mk & 4) != 0, ptr = CR[i].area && !(mk & 3);
                if (!lit && !ptr) continue;
                uint32_t v = c32(a), t = v & ~1u;
                bool th = v & 1;
                if (!cr_area(t)) continue;
                uint8_t *tm = cr_mark(t);
                if (!tm || (*tm & 3)) continue;
                if (ptr || !th) {
                    if (th && !(c16(t) >= 0xB400 && c16(t) < 0xB600)) continue;
                    if (!th && ((t & 3) || !((c32(t) & 0xFFFF0000u) == 0xE92D0000u || c32(t) == 0xE52DE004u))) continue;
                }
                push(t, th);
            }
        if (!nWK) break;
    }
    unsigned nsites = 0;
    for (unsigned i = 0; i < nCR; i++) {
        for (uint32_t a = CR[i].lo; a < CR[i].hi; a += 2) {
            uint8_t mk = CR[i].mark[a - CR[i].lo];
            if (mk & 4) continue;
            if (mk & 1) {
                uint16_t h = c16(a);
                if ((h & 0xFF00) == 0xDF00) nsites += add_site(idx, a, true, h, h & 0xFF, true, 0);
            } else if ((mk & 2) && !(a & 3)) {
                uint32_t w = c32(a);
                int k = fv_classify_arm(w);
                if (k == -1) nsites += add_site(idx, a, false, w, w & 0xFFFFFF, true, 0);
                else if (k > 0) nsites += add_site(idx, a, false, w, 0, false, k);
            }
        }
    }
    for (unsigned i = 0; i < nCR; i++) free(CR[i].mark);
    return nsites;
}

/* a VKP byte v for flash address a: where an mkimage edit (udf trap site, HLE entry) sits and v is the edit's
 * ORIGINAL byte, the edit stays (the patch keeps that instruction as it was) — as the flash mode does (fv_program) */
static uint8_t xlat(uint32_t a, uint8_t v)
{
    uint8_t ob, nb;
    unsigned k;
    if (fv_edit_at(a, &ob, &nb, &k) && v == ob && base_at(a) == nb) return nb;
    return v;
}
/* the byte as the original firmware had it (mkimage edits undone), for comparing with VKP old data */
static uint8_t view_at(uint32_t a)
{
    uint8_t c = *cur_at(a), ob, nb;
    unsigned k;
    if (c == base_at(a) && fv_edit_at(a, &ob, &nb, &k) && c == nb) return ob;
    return c;
}

/* one patch: returns 1 applied, 0 built in, -1 skipped (why in `why`) */
static bool independent;

static int one_patch(int idx, const char *text, size_t len, char *why, size_t wn, unsigned *nbytes, unsigned *nsites)
{
    vkp_t v;
    *nbytes = *nsites = 0;
    if (vkp_parse(text, len, &v)) { snprintf(why, wn, "syntax: %s", v.err); vkp_free(&v); return -1; }
    int rc = -1;
    if (!v.n) { snprintf(why, wn, "empty: no records"); goto out; }
    if (v.ph_new) { snprintf(why, wn, "placeholders: %u bytes of new data must be filled in by hand", v.ph_new); goto out; }
    for (unsigned i = 0; i < v.n; i++) {
        vkp_rec_t *r = &v.r[i];
        if (!in_flash(r->addr, r->nnew) || (r->nold && !in_flash(r->addr, r->nold))) {
            snprintf(why, wn, "area: %08X (line %d) is outside the flash", r->addr, r->line);
            goto out;
        }
        for (uint32_t k = 0; k < r->nnew; k++)
            if (!area_ok(r->addr + k)) {
                snprintf(why, wn, "area: %08X (line %d) is %s", r->addr + k, r->line,
                         r->addr + k < 0xA0060000u ? "the boot core" : r->addr + k < 0xA0081000u ? "EEPROM (EELITE) / boot info" :
                         "FFS / EEPROM (user data)");
                goto out;
            }
    }
    /* pass A: final state, built in? */
    nUL = 0;
    for (unsigned i = 0; i < v.n; i++)
        for (uint32_t k = 0; k < v.r[i].nnew; k++) wr(v.r[i].addr + k, xlat(v.r[i].addr + k, v.r[i].nw[k]));
    size_t changed = nUL;
    rollback();
    if (!changed) { rc = 0; goto out; }
    /* other patches of this start: every written byte range */
    for (unsigned i = 0; i < v.n; i++) {
        vkp_rec_t *r = &v.r[i];
        int who = claimed_by(r->addr, r->addr + r->nnew);
        if (who >= 0) {
            snprintf(why, wn, "conflict: %08X (line %d) is changed by patch %s", r->addr, r->line, basename_of(names[who]));
            goto out;
        }
    }
    /* pass B: old bytes, in order (a later record may rewrite an earlier one) */
    for (unsigned i = 0; i < v.n; i++) {
        vkp_rec_t *r = &v.r[i];
        bool is_new = true, is_old = r->nold > 0, ff = true;
        for (uint32_t k = 0; k < r->nnew; k++) {
            uint8_t c = view_at(r->addr + k);
            if (c != r->nw[k]) is_new = false;
            if (c != 0xFF) ff = false;
        }
        for (uint32_t k = 0; is_old && k < r->nold; k++)
            if (r->omask[k] && view_at(r->addr + k) != r->old[k]) is_old = false;
        if (!is_new && !is_old && !(r->nold == 0 && ff)) {
            char got[20] = "", exp[20] = "";
            uint32_t n = r->nold ? r->nold : r->nnew;
            bool want_ff = true;
            for (uint32_t k = 0; k < n; k++) if (r->nold && r->old[k] != 0xFF) want_ff = false;
            for (uint32_t k = 0; k < n && k < 8; k++) {
                snprintf(got + 2 * k, 3, "%02X", view_at(r->addr + k));
                snprintf(exp + 2 * k, 3, "%02X", r->nold ? r->old[k] : 0xFF);
            }
            snprintf(why, wn, "mismatch: %08X (line %d) has %s%s, patch expects %s%s%s", r->addr, r->line, got,
                     n > 8 ? ".." : "", exp, n > 8 ? ".." : "",
                     want_ff ? " (free space already used by another patch in this firmware)" : "");
            rollback();
            goto out;
        }
        for (uint32_t k = 0; k < r->nnew; k++) wr(r->addr + k, xlat(r->addr + k, r->nw[k]));
    }
    /* el71-native: every changed byte */
    for (size_t j = 0; j < nUL; j++) {
        uint32_t a = UL[j].a;
        uint8_t ob, nb;
        unsigned kind;
        const range_t *nr;
        if (*cur_at(a) == base_at(a)) continue;
        if (fv_edit_at(a, &ob, &nb, &kind)) {
            snprintf(why, wn, "el71-native: %08X is %s", a, kind == 21 ? "a base patch of el71-native (patches/vkp.list)" :
                     kind >= 16 && kind <= 19 ? "an HLE hook of el71-native" : kind == 20 ? "an MMIO alias of el71-native" :
                     "a trap site of el71-native (svc/msr/cp15 -> udf)");
            rollback();
            goto out;
        }
        if ((nr = native_at(a))) {
            snprintf(why, wn, "el71-native: %08X is inside %s, replaced by the runner (HLE)", a, nr->name);
            rollback();
            goto out;
        }
    }
    *nsites = census(idx, nbytes);
    if (independent) {                          /* compatibility table: every patch alone against the image */
        size_t keep = nST;
        rollback();
        nST = (unsigned)keep;
    } else for (unsigned i = 0; i < v.n; i++) claim(v.r[i].addr, v.r[i].addr + v.r[i].nnew, idx);
    nUL = 0;
    rc = 1;
out:
    vkp_free(&v);
    return rc;
}

static char *read_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    size_t cap = 4096, n = 0;
    char *b = malloc(cap);
    size_t r;
    while ((r = fread(b + n, 1, cap - n, f)) > 0) {
        n += r;
        if (n == cap) b = realloc(b, cap *= 2);
    }
    fclose(f);
    *len = n;
    return b;
}


/* run over a list of VKP paths, status lines to out; returns number applied */
static int run_list(char **paths, unsigned n, FILE *out)
{
    int applied = 0;
    names = paths;
    nnames = n;
    for (unsigned i = 0; i < n; i++) {
        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        size_t len;
        char why[256] = "";
        unsigned nb = 0, ns = 0;
        char *text = read_file(paths[i], &len);
        int rc;
        if (!text) { snprintf(why, sizeof why, "missing: %s", strerror(errno)); rc = -1; }
        else rc = one_patch((int)i, text, len, why, sizeof why, &nb, &ns);
        free(text);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        double ms = (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
        const char *nm = basename_of(paths[i]);
        if (rc > 0) {
            applied++;
            fprintf(out, "%s applied %u bytes, %u trap sites (%.1f ms)\n", nm, nb, ns, ms);
            LOGI("rtpatch", "%s: applied, %u bytes, %u trap sites (%.1f ms)", nm, nb, ns, ms);
        } else if (rc == 0) {
            fprintf(out, "%s builtin already in the image (0 bytes to change)\n", nm);
            LOGI("rtpatch", "%s: already in the image", nm);
        } else {
            fprintf(out, "%s skipped %s\n", nm, why);
            LOGW("rtpatch", "%s: SKIPPED: %s", nm, why);
        }
    }
    return applied;
}

/* ======================================================================== journal (<work>.rtpatch) */
static void journal_undo(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) return;
    char *l = NULL;
    size_t cap = 0;
    unsigned nres = 0, nleft = 0;
    while (getline(&l, &cap, f) > 0) {
        unsigned a;
        int pos = 0;
        if (l[0] != 'w' || sscanf(l, "w %x %n", &a, &pos) != 1) continue;
        char *o = l + pos, *sp = strchr(o, ' ');
        if (!sp) continue;
        size_t n = (size_t)(sp - o) / 2;
        char *nw = sp + 1;
        if (!n || !in_flash(a, (uint32_t)n) || strlen(nw) < 2 * n) continue;
        bool is_new = true, is_old = true;
        uint8_t ob[256], nb[256];
        if (n > sizeof ob) continue;
        for (size_t k = 0; k < n; k++) {
            ob[k] = (uint8_t)(hexv(o[2 * k]) * 16 + hexv(o[2 * k + 1]));
            nb[k] = (uint8_t)(hexv(nw[2 * k]) * 16 + hexv(nw[2 * k + 1]));
            uint8_t c = file_at(a + k);
            if (c != nb[k]) is_new = false;
            if (c != ob[k]) is_old = false;
        }
        if (is_new) {
            for (size_t k = 0; k < n; k++) {
                uint32_t x = a + k - FLASH_BASE;
                pg_base[x / PG][x % PG] = pg_cur[x / PG][x % PG] = ob[k];
            }
            nres++;
        } else if (!is_old) nleft++;
    }
    free(l);
    fclose(f);
    if (nleft) LOGW("rtpatch", "%u journal ranges were changed since the last start (firmware / flash mode): left as they are", nleft);
    LOGI("rtpatch", "undo of the last start's patches: %u ranges", nres);
}

/* runs (cur vs base) in page order, max 128 bytes each; cb per run */
static unsigned diff_runs(bool vs_file, void (*cb)(uint32_t a, uint32_t n, void *u), void *u)
{
    unsigned nr = 0;
    for (unsigned i = 0; i < NPG; i++) {
        if (!pg_cur[i]) continue;
        const uint8_t *ref = vs_file ? pg_file[i] : pg_base[i];
        for (uint32_t k = 0; k < PG;) {
            if (pg_cur[i][k] == ref[k]) { k++; continue; }
            uint32_t s = k;
            while (k < PG && pg_cur[i][k] != ref[k] && k - s < 128) k++;
            cb(FLASH_BASE + i * PG + s, k - s, u);
            nr++;
        }
    }
    return nr;
}
static void jw(uint32_t a, uint32_t n, void *u)
{
    FILE *f = u;
    fprintf(f, "w %08x ", a);
    for (uint32_t k = 0; k < n; k++) fprintf(f, "%02x", base_at(a + k));
    fputc(' ', f);
    for (uint32_t k = 0; k < n; k++) fprintf(f, "%02x", *cur_at(a + k));
    fputc('\n', f);
}
static void fw(uint32_t a, uint32_t n, void *u)
{
    int fd = *(int *)u;
    uint8_t b[128];
    for (uint32_t k = 0; k < n; k++) b[k] = *cur_at(a + k);
    if (pwrite(fd, b, n, a - FLASH_BASE) != (ssize_t)n) die("rtpatch: pwrite %08x: %s", a, strerror(errno));
}
static void cnt(uint32_t a, uint32_t n, void *u) { (void)a; *(unsigned *)u += n; }

/* enabled list: DIR/enabled.txt or comma list */
static unsigned load_names(const char *dir, const char *list, char ***out)
{
    char **v = NULL;
    unsigned n = 0, cap = 0;
    char *buf = NULL;
    size_t len = 0;
    if (list && !strcmp(list, "@all")) {         /* every VKP of the folder (sorted), each alone */
        char p[1024];
        snprintf(p, sizeof p, "%s/vkp", dir);
        struct dirent **de;
        int nd = scandir(p, &de, NULL, alphasort);
        size_t cap2 = 1;
        buf = malloc(1);
        buf[0] = 0;
        for (int i = 0; i < nd; i++) {
            size_t l = strlen(de[i]->d_name);
            if (l > 4 && !strcmp(de[i]->d_name + l - 4, ".vkp")) {
                buf = realloc(buf, cap2 + l + 1);
                strcat(buf, de[i]->d_name);
                strcat(buf, "\n");
                cap2 += l + 1;
            }
            free(de[i]);
        }
        if (nd > 0) free(de);
        len = strlen(buf);
        independent = true;
    } else if (list && strcmp(list, "-")) { buf = strdup(list); len = strlen(buf); for (char *p = buf; *p; p++) if (*p == ',') *p = '\n'; }
    else {
        char p[1024];
        snprintf(p, sizeof p, "%s/enabled.txt", dir);
        buf = read_file(p, &len);
        if (!buf) { *out = NULL; return 0; }
        buf = realloc(buf, len + 1);
        buf[len] = 0;
    }
    for (char *s = strtok(buf, "\r\n"); s; s = strtok(NULL, "\r\n")) {
        while (*s == ' ' || *s == '\t') s++;
        if (!*s || *s == '#' || strchr(s, '/') || strstr(s, "..")) continue;
        bool dup = false;
        for (unsigned i = 0; i < n; i++) if (!strcmp(basename_of(v[i]), s)) dup = true;
        if (dup) continue;
        if (n == cap) { cap = cap ? 2 * cap : 16; v = realloc(v, cap * sizeof *v); }
        size_t pl = strlen(dir) + strlen(s) + 8;
        v[n] = malloc(pl);
        snprintf(v[n], pl, "%s/vkp/%s", dir, s);
        n++;
    }
    free(buf);
    *out = v;
    return n;
}

static void free_names(char **v, unsigned n) { for (unsigned i = 0; i < n; i++) free(v[i]); free(v); }

static void reset_run(void)
{
    nCL = 0;
    nUL = 0;
}

void rtp_startup(const char *work, const char *patches_bin, const char *image, bool apply)
{
    if (!work) return;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    char jpath[1024];
    snprintf(jpath, sizeof jpath, "%s.rtpatch", work);
    const char *dir = getenv("EL71_PATCHES");
    char **paths = NULL;
    unsigned n = apply && dir && *dir ? load_names(dir, NULL, &paths) : 0;
    struct stat st;
    bool have_j = !stat(jpath, &st);
    if (!have_j && !n) {                       /* the default: nothing to do, nothing read */
        if (apply && dir && *dir) {
            char sp[1024];
            snprintf(sp, sizeof sp, "%s/status.txt", dir);
            unlink(sp);
        }
        return;
    }
    src_fd = open(work, O_RDWR | O_CLOEXEC);
    if (src_fd < 0) die("rtpatch: %s: %s", work, strerror(errno));
    src_mem = NULL;
    if (have_j) journal_undo(jpath);
    if (n) {
        if (!fv_nedits() && fv_load(patches_bin, work)) LOGW("rtpatch", "no mkimage edit list: el71-native conflicts not checked");
        native_load(image);
        char sp[1024], tp[1100];
        snprintf(sp, sizeof sp, "%s/status.txt", dir);
        snprintf(tp, sizeof tp, "%s.tmp", sp);
        FILE *so = fopen(tp, "w");
        if (!so) so = fopen("/dev/null", "w");
        time_t now = time(NULL);
        fprintf(so, "# el71-native runtime patches, start %s", ctime(&now));
        reset_run();
        int na = run_list(paths, n, so);
        unsigned nb = 0;
        diff_runs(false, cnt, &nb);
        fprintf(so, "# %d of %u applied, %u bytes, %u trap sites\n", na, n, nb, nST);
        fclose(so);
        rename(tp, sp);
    } else if (apply && dir && *dir) {
        char sp[1024];
        snprintf(sp, sizeof sp, "%s/status.txt", dir);
        unlink(sp);
    }
    /* journal first, then the bytes */
    unsigned nj = 0;
    diff_runs(false, cnt, &nj);
    if (nj) {
        char tp[1100];
        snprintf(tp, sizeof tp, "%s.tmp", jpath);
        FILE *f = fopen(tp, "w");
        if (!f) die("rtpatch: %s: %s", tp, strerror(errno));
        fprintf(f, "# el71-native runtime patches journal v1: w ADDR BYTES_BEFORE BYTES_WRITTEN (src/rtpatch.c)\n");
        diff_runs(false, jw, f);
        fflush(f);
        fsync(fileno(f));
        fclose(f);
        if (rename(tp, jpath)) die("rtpatch: rename %s: %s", jpath, strerror(errno));
    }
    unsigned nw = 0;
    diff_runs(true, cnt, &nw);
    diff_runs(true, fw, &src_fd);
    if (nw) fdatasync(src_fd);
    if (!nj) unlink(jpath);
    close(src_fd);
    src_fd = -1;
    pg_free_all();
    free_names(paths, n);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    LOGI("rtpatch", "%s: %u patched bytes, %u bytes written to %s, %u trap sites, %.1f ms",
         apply ? "runtime patches" : "runtime patches undone (flash mode)", nj, nw, work, nST,
         (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6);
}

void rtp_register_sites(void)
{
    if (nST) LOGI("rtpatch", "%u trap sites from runtime patches -> trap table %d", nST, trap_add_sites(ST, nST));
}

int rtp_check(const char *work, const char *patches_bin, const char *image, const char *names_list)
{
    const char *dir = getenv("EL71_PATCHES");
    if (!dir || !*dir) { printf("error EL71_PATCHES not set\n"); return 1; }
    struct stat st;
    const char *src = work && !stat(work, &st) ? work : image;
    src_fd = open(src, O_RDONLY | O_CLOEXEC);
    if (src_fd < 0) { printf("error %s: %s\n", src, strerror(errno)); return 1; }
    src_mem = NULL;
    if (src == work) {
        char jpath[1024];
        snprintf(jpath, sizeof jpath, "%s.rtpatch", work);
        journal_undo(jpath);
    }
    if (fv_load(patches_bin, work ? work : image)) printf("# warning: no patches.bin, el71-native conflicts not checked\n");
    native_load(image);
    char **paths;
    unsigned n = load_names(dir, names_list, &paths);
    reset_run();
    run_list(paths, n, stdout);
    free_names(paths, n);
    close(src_fd);
    src_fd = -1;
    pg_free_all();
    return 0;
}

int rtp_run_mem(uint8_t *img, const char *const *paths, unsigned n, FILE *out)
{
    src_mem = img;
    src_fd = -1;
    reset_run();
    nST = 0;
    char **p = malloc((n ? n : 1) * sizeof *p);
    for (unsigned i = 0; i < n; i++) p[i] = (char *)paths[i];
    int na = run_list(p, n, out);
    for (unsigned i = 0; i < NPG; i++) if (pg_cur[i]) memcpy(img + (size_t)i * PG, pg_cur[i], PG);
    free(p);
    pg_free_all();
    src_mem = NULL;
    return na;
}
