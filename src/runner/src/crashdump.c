/* crashdump.c — compressed memory dump of the guest at a crash (crashdump.h). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <time.h>
#include <dirent.h>
#include <sys/statvfs.h>
#include "crashdump.h"
#include "crash.h"
#include "log.h"
#include "mem.h"
#include "mmu.h"
#include "vcpu.h"
#include "exthp.h"

/* ---------------- CRC-32 (gzip) ---------------- */
static uint32_t crc_tab[256];
static pthread_once_t crc_once = PTHREAD_ONCE_INIT;
static void crc_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_tab[i] = c;
    }
}
uint32_t cd_crc32(uint32_t crc, const void *p, size_t n)
{
    pthread_once(&crc_once, crc_init);
    const uint8_t *b = p;
    crc = ~crc;
    while (n--) crc = crc_tab[(crc ^ *b++) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

/* ---------------- deflate, one fixed-Huffman block, greedy LZ77 (hash chains, depth 8) ----------------
 * Not zlib's ratio, but RAM dumps are mostly zero runs and repeated structures: ~5-10x on SDRAM. */
#define WIN      32768u
#define CHUNK    (1u << 20)
#define MAXM     258u
#define HBITS    15
#define DEPTH    8
#define OUTSZ    (256u << 10)

struct gz_enc {
    int fd, err;
    uint8_t *buf;           /* [0, have): window (pos - WIN ..) + pending input */
    uint32_t have, pos;
    int32_t *head, *prev, *tmp;   /* hash chains, positions in buf */
    uint64_t bitbuf;
    int nbits;
    uint8_t *out;
    uint32_t nout;
    uint64_t in_total, out_total;
    uint32_t crc;
};

static void out_flush(gz_enc_t *g)
{
    uint32_t k = 0;
    while (k < g->nout && !g->err) {
        ssize_t w = write(g->fd, g->out + k, g->nout - k);
        if (w < 0) { if (errno == EINTR) continue; g->err = -errno; break; }
        k += (uint32_t)w;
    }
    g->out_total += g->nout;
    g->nout = 0;
}
static inline void out_byte(gz_enc_t *g, uint8_t b)
{
    g->out[g->nout++] = b;
    if (g->nout == OUTSZ) out_flush(g);
}
static inline void put_bits(gz_enc_t *g, uint32_t v, int n)   /* LSB first */
{
    g->bitbuf |= (uint64_t)v << g->nbits;
    g->nbits += n;
    while (g->nbits >= 8) { out_byte(g, (uint8_t)g->bitbuf); g->bitbuf >>= 8; g->nbits -= 8; }
}
static inline uint32_t rev(uint32_t v, int n) { uint32_t r = 0; while (n--) { r = r << 1 | (v & 1); v >>= 1; } return r; }
/* fixed literal/length code of symbol s (0..287), MSB-first code -> reversed for the LSB-first stream */
static uint16_t lit_code[288];
static uint8_t lit_len[288];
static uint16_t len_sym[MAXM + 1];       /* length 3..258 -> symbol 257..285 */
static uint8_t len_xb[MAXM + 1];
static uint16_t len_xv[MAXM + 1];
static const uint16_t len_base[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83,
                                       99, 115, 131, 163, 195, 227, 258 };
static const uint8_t len_ext[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
static const uint16_t dist_base[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769,
                                        1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577 };
static const uint8_t dist_ext[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11,
                                      12, 12, 13, 13 };
static pthread_once_t tab_once = PTHREAD_ONCE_INIT;
static void tab_init(void)
{
    for (int s = 0; s < 288; s++) {
        uint32_t c; int n;
        if (s < 144) { c = 0x30 + s; n = 8; }
        else if (s < 256) { c = 0x190 + (s - 144); n = 9; }
        else if (s < 280) { c = s - 256; n = 7; }
        else { c = 0xC0 + (s - 280); n = 8; }
        lit_code[s] = (uint16_t)rev(c, n);
        lit_len[s] = (uint8_t)n;
    }
    for (int i = 0; i < 29; i++) {
        int span = i == 28 ? 1 : 1 << len_ext[i];
        for (int k = 0; k < span && len_base[i] + k <= (int)MAXM; k++) {
            int L = len_base[i] + k;
            if (i == 27 && L == 258) break;      /* 258 has its own code 285 */
            len_sym[L] = (uint16_t)(257 + i);
            len_xb[L] = len_ext[i];
            len_xv[L] = (uint16_t)k;
        }
    }
    len_sym[258] = 285; len_xb[258] = 0; len_xv[258] = 0;
}
static inline void emit_lit(gz_enc_t *g, uint8_t b) { put_bits(g, lit_code[b], lit_len[b]); }
static inline void emit_match(gz_enc_t *g, uint32_t len, uint32_t dist)
{
    uint32_t s = len_sym[len];
    put_bits(g, lit_code[s], lit_len[s]);
    if (len_xb[len]) put_bits(g, len_xv[len], len_xb[len]);
    int d = 0;
    while (d < 29 && dist_base[d + 1] <= dist) d++;
    put_bits(g, rev((uint32_t)d, 5), 5);
    if (dist_ext[d]) put_bits(g, dist - dist_base[d], dist_ext[d]);
}
static inline uint32_t hash3(const uint8_t *p) { return ((p[0] << 10) ^ (p[1] << 5) ^ p[2]) & ((1u << HBITS) - 1); }

/* encode buf[pos, end) (end <= have; matches may look up to `have`) */
static void encode(gz_enc_t *g, uint32_t end)
{
    uint8_t *b = g->buf;
    uint32_t p = g->pos;
    while (p < end) {
        uint32_t best = 0, bdist = 0;
        uint32_t lim = g->have - p < MAXM ? g->have - p : MAXM;
        if (lim >= 3) {
            uint32_t h = hash3(b + p);
            int32_t c = g->head[h];
            for (int d = 0; d < DEPTH && c >= 0 && p - (uint32_t)c <= WIN; d++) {
                const uint8_t *x = b + c, *y = b + p;
                if (x[best] == y[best] && x[0] == y[0]) {
                    uint32_t l = 0;
                    while (l < lim && x[l] == y[l]) l++;
                    if (l > best) { best = l; bdist = p - (uint32_t)c; if (l == lim) break; }
                }
                c = g->prev[c % WIN];
            }
            g->prev[p % WIN] = g->head[h];
            g->head[h] = (int32_t)p;
        }
        if (best >= 3) {
            emit_match(g, best, bdist);
            /* insert the positions inside short matches only (long ones are zero runs / copies: speed) */
            if (best <= 32)
                for (uint32_t k = 1; k < best && p + k + 3 <= g->have; k++) {
                    uint32_t h = hash3(b + p + k);
                    g->prev[(p + k) % WIN] = g->head[h];
                    g->head[h] = (int32_t)(p + k);
                }
            p += best;
        } else {
            emit_lit(g, b[p]);
            p++;
        }
    }
    g->pos = p;
}

/* move the window down: keep the last WIN bytes before pos */
static void slide(gz_enc_t *g)
{
    if (g->pos <= WIN) return;
    uint32_t sh = g->pos - WIN;
    memmove(g->buf, g->buf + sh, g->have - sh);
    g->have -= sh;
    g->pos -= sh;
    for (uint32_t i = 0; i < (1u << HBITS); i++) g->head[i] = g->head[i] >= (int32_t)sh ? g->head[i] - (int32_t)sh : -1;
    /* prev[] is indexed by position % WIN: rebuild it relative to the new positions */
    int32_t *np = g->prev;
    int32_t *tmp = g->tmp;
    for (uint32_t i = 0; i < WIN; i++) tmp[i] = -1;
    for (uint32_t q = 0; q < g->pos; q++) {
        int32_t v = np[(q + sh) % WIN];
        tmp[q % WIN] = v >= (int32_t)sh ? v - (int32_t)sh : -1;
    }
    memcpy(np, tmp, sizeof(int32_t) * WIN);
}

gz_enc_t *gz_open(int fd)
{
    pthread_once(&tab_once, tab_init);
    gz_enc_t *g = calloc(1, sizeof *g);
    if (!g) return NULL;
    g->fd = fd;
    g->buf = malloc(WIN + CHUNK + MAXM);
    g->head = malloc(sizeof(int32_t) << HBITS);
    g->prev = malloc(sizeof(int32_t) * WIN);
    g->tmp = malloc(sizeof(int32_t) * WIN);
    g->out = malloc(OUTSZ);
    if (!g->buf || !g->head || !g->prev || !g->tmp || !g->out) {
        free(g->tmp); free(g->buf); free(g->head); free(g->prev); free(g->out); free(g);
        return NULL;
    }
    for (uint32_t i = 0; i < (1u << HBITS); i++) g->head[i] = -1;
    for (uint32_t i = 0; i < WIN; i++) g->prev[i] = -1;
    static const uint8_t hdr[10] = { 0x1F, 0x8B, 8, 0, 0, 0, 0, 0, 0, 3 };   /* no name, OS = Unix */
    for (int i = 0; i < 10; i++) out_byte(g, hdr[i]);
    put_bits(g, 1, 1);          /* BFINAL: the whole stream is one block */
    put_bits(g, 1, 2);          /* BTYPE 01 = fixed Huffman */
    return g;
}

int gz_put(gz_enc_t *g, const void *p, size_t n)
{
    const uint8_t *s = p;
    g->crc = cd_crc32(g->crc, p, n);
    g->in_total += n;
    while (n && !g->err) {
        uint32_t room = WIN + CHUNK + MAXM - g->have;
        uint32_t k = n < room ? (uint32_t)n : room;
        memcpy(g->buf + g->have, s, k);
        g->have += k;
        s += k;
        n -= k;
        if (g->have == WIN + CHUNK + MAXM) {
            encode(g, g->have - MAXM);
            slide(g);
        }
    }
    return g->err;
}

int gz_close(gz_enc_t *g, uint64_t *out_bytes)
{
    encode(g, g->have);
    put_bits(g, lit_code[256], lit_len[256]);
    if (g->nbits) put_bits(g, 0, 8 - g->nbits);
    uint32_t t[2] = { g->crc, (uint32_t)g->in_total };
    for (int i = 0; i < 2; i++)
        for (int k = 0; k < 4; k++) out_byte(g, (uint8_t)(t[i] >> (8 * k)));
    out_flush(g);
    int err = g->err;
    if (out_bytes) *out_bytes = g->out_total;
    free(g->tmp); free(g->buf); free(g->head); free(g->prev); free(g->out); free(g);
    return err;
}

/* ---------------- MD5 (RFC 1321), for the build stamps in the metadata ---------------- */
typedef struct { uint32_t h[4]; uint64_t len; uint8_t b[64]; uint32_t n; } md5_t;
static void md5_blk(md5_t *m, const uint8_t *p)
{
    static const uint32_t K[64] = {
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501, 0x698098d8,
        0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340,
        0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87,
        0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c,
        0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039,
        0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92,
        0xffeff47d, 0x85845dd1, 0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb,
        0xeb86d391 };
    static const uint8_t R[16] = { 7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21 };
    uint32_t w[16], a = m->h[0], b = m->h[1], c = m->h[2], d = m->h[3];
    for (int i = 0; i < 16; i++) w[i] = p[4 * i] | p[4 * i + 1] << 8 | p[4 * i + 2] << 16 | (uint32_t)p[4 * i + 3] << 24;
    for (int i = 0; i < 64; i++) {
        uint32_t f; int g;
        if (i < 16) { f = (b & c) | (~b & d); g = i; }
        else if (i < 32) { f = (d & b) | (~d & c); g = (5 * i + 1) & 15; }
        else if (i < 48) { f = b ^ c ^ d; g = (3 * i + 5) & 15; }
        else { f = c ^ (b | ~d); g = (7 * i) & 15; }
        uint32_t t = d; d = c; c = b;
        uint32_t x = a + f + K[i] + w[g];
        int r = R[(i / 16) * 4 + (i & 3)];
        b = b + (x << r | x >> (32 - r));
        a = t;
    }
    m->h[0] += a; m->h[1] += b; m->h[2] += c; m->h[3] += d;
}
static void md5_put(md5_t *m, const uint8_t *p, size_t n)
{
    m->len += n;
    while (n) {
        uint32_t k = 64 - m->n < n ? 64 - m->n : (uint32_t)n;
        memcpy(m->b + m->n, p, k);
        m->n += k; p += k; n -= k;
        if (m->n == 64) { md5_blk(m, m->b); m->n = 0; }
    }
}
void cd_md5_file(const char *path, char out[33])
{
    snprintf(out, 33, "?");
    int fd = path ? open(path, O_RDONLY | O_CLOEXEC) : -1;
    if (fd < 0) return;
    md5_t m = { { 0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476 }, 0, { 0 }, 0 };
    uint8_t *buf = malloc(64 << 10);
    if (!buf) { close(fd); return; }
    ssize_t r;
    while ((r = read(fd, buf, 64 << 10)) > 0) md5_put(&m, buf, (size_t)r);   /* (was sizeof buf: 4-byte reads, 30 s) */
    close(fd);
    free(buf);
    if (r < 0) return;
    uint64_t bits = m.len * 8;
    uint8_t pad = 0x80, z = 0;
    md5_put(&m, &pad, 1);
    while (m.n != 56) md5_put(&m, &z, 1);
    uint8_t L[8];
    for (int i = 0; i < 8; i++) L[i] = (uint8_t)(bits >> (8 * i));
    md5_put(&m, L, 8);
    for (int i = 0; i < 16; i++) snprintf(out + 2 * i, 3, "%02x", (m.h[i / 4] >> (8 * (i % 4))) & 0xFF);
}

/* ---------------- dump stream ---------------- */
#define PG 4096u
static volatile uint64_t cd_done, cd_total;   /* progress of crashdump_write_fd (bytes of the stream) */
static volatile int cd_abort;                 /* set: stop after the current page, close the gzip (partial dump) */
static volatile int cd_partial;               /* the last crashdump_write_fd stopped early */
void crashdump_set_abort(int on) { cd_abort = on; }
int crashdump_was_partial(void) { return cd_partial; }
typedef struct { int reg; uint32_t base, size; uint64_t off; } run_t;

static bool page_ok(const cd_region_t *r, uint32_t a, const uint8_t **src)
{
    const uint8_t *p;
    if (r->host) p = r->host + (a - r->base);
    else {
        if (!mem_readable(a, PG)) return false;
        p = (const uint8_t *)(uintptr_t)a;
    }
    *src = p;
    const uint64_t *q = (const uint64_t *)p;
    for (unsigned i = 0; i < PG / 8; i++) if (q[i]) return true;
    return false;                                   /* all zero: left out */
}

int crashdump_write_fd(int fd, const cd_region_t *rg, int n, const char *meta, uint64_t *raw_bytes, uint64_t *gz_bytes)
{
    /* runs of dumpable pages */
    int cap = 256, nr = 0;
    run_t *runs = malloc(sizeof *runs * cap);
    if (!runs) return -ENOMEM;
    for (int i = 0; i < n; i++) {
        bool in = false;
        for (uint32_t a = rg[i].base; a - rg[i].base < rg[i].size; a += PG) {
            const uint8_t *s;
            uint32_t len = rg[i].size - (a - rg[i].base) < PG ? rg[i].size - (a - rg[i].base) : PG;
            bool ok = len == PG ? page_ok(&rg[i], a, &s) : (rg[i].host || mem_readable(a, len));
            if (ok && in) { runs[nr - 1].size += len; continue; }
            in = ok;
            if (!ok) continue;
            if (nr == cap) {
                run_t *nw = realloc(runs, sizeof *runs * (cap *= 2));
                if (!nw) { free(runs); return -ENOMEM; }
                runs = nw;
            }
            runs[nr++] = (run_t){ i, a, len, 0 };
        }
    }
    /* header: size first (offsets are hex of fixed width), then the text */
    size_t hl = strlen("EL71RAM 1\n") + strlen(meta) + strlen("end\n");
    for (int i = 0; i < nr; i++) hl += strlen("run  00000000 00000000 0000000000\n") + strlen(rg[runs[i].reg].name);
    uint64_t off = (hl + PG - 1) / PG * PG;
    const size_t hdr_len = (size_t)off;
    char *h = calloc(1, hdr_len + 1);
    if (!h) { free(runs); return -ENOMEM; }
    int k = snprintf(h, hdr_len + 1, "EL71RAM 1\n%s", meta);
    for (int i = 0; i < nr; i++) {
        runs[i].off = off;
        k += snprintf(h + k, hdr_len + 1 - k, "run %s %08x %08x %010llx\n", rg[runs[i].reg].name, runs[i].base,
                      runs[i].size, (unsigned long long)off);
        off += runs[i].size;
    }
    k += snprintf(h + k, hdr_len + 1 - k, "end\n");
    gz_enc_t *g = gz_open(fd);
    if (!g) { free(h); free(runs); return -ENOMEM; }
    cd_total = off;
    cd_done = 0;
    cd_partial = 0;
    gz_put(g, h, hdr_len);
    free(h);
    cd_done = hdr_len;
    static const uint8_t zero[PG];
    const char *se = getenv("EL71_CRASH_DUMP_SLOW_MS");    /* test: pause per MB (progress / partial dump tests) */
    const long slow_ms = se ? atol(se) : 0;
    for (int i = 0; i < nr && !g->err && !cd_partial; i++) {
        const cd_region_t *r = &rg[runs[i].reg];
        for (uint32_t a = runs[i].base; a - runs[i].base < runs[i].size; a += PG) {
            if (cd_abort) { cd_partial = 1; break; }   /* the stream ends here: still a valid gzip (el71dump.py) */
            uint32_t len = runs[i].size - (a - runs[i].base) < PG ? runs[i].size - (a - runs[i].base) : PG;
            const uint8_t *s = r->host ? r->host + (a - r->base)
                             : mem_readable(a, len) ? (const uint8_t *)(uintptr_t)a : zero;
            gz_put(g, s, len);
            cd_done += len;
            if (slow_ms > 0 && !(cd_done & 0xFFFFF)) {
                struct timespec ts = { slow_ms / 1000, slow_ms % 1000 * 1000000L };
                nanosleep(&ts, NULL);
            }
        }
    }
    uint64_t raw = g->in_total;
    int err = gz_close(g, gz_bytes);
    if (raw_bytes) *raw_bytes = raw;
    free(runs);
    return err;
}

/* ---------------- at a crash ---------------- */
static pthread_t dump_thr;
static volatile int dump_state;          /* CD_NONE .. CD_FAILED (crashdump.h) */
static char dump_path[600];
static char dump_msg[160];               /* reason of a skip / failure, for the crash screen */

static int dumps_keep(void)
{
    const char *e = getenv("EL71_CRASH_DUMPS");
    return e && *e ? atoi(e) : 2;
}

static int ram_cmp(const void *a, const void *b) { return strcmp(*(char *const *)a, *(char *const *)b); }

static void prune(const char *dir, int keep)
{
    static char names[128][64];
    static char *ptr[128];
    int n = 0;
    DIR *d = opendir(dir);
    if (!d) return;
    struct dirent *de;
    while ((de = readdir(d)) && n < 128) {
        size_t l = strlen(de->d_name);
        if (strncmp(de->d_name, "crash-", 6) || l < 14 || l >= 64) continue;
        /* *.ram.gz.part = left by a runner killed while dumping: a readable partial gzip, counted as a dump */
        if (strcmp(de->d_name + l - 7, ".ram.gz") && (l < 12 || strcmp(de->d_name + l - 12, ".ram.gz.part"))) continue;
        snprintf(names[n], sizeof names[n], "%s", de->d_name);
        ptr[n] = names[n];
        n++;
    }
    closedir(d);
    qsort(ptr, n, sizeof ptr[0], ram_cmp);
    for (int i = 0; i < n - keep; i++) {
        char p[700];
        snprintf(p, sizeof p, "%s/%s", dir, ptr[i]);
        unlink(p);
        LOGI("crash", "old dump %s removed (keep %d)", ptr[i], keep);
    }
}

static void *dump_main(void *arg)
{
    (void)arg;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    const crash_info_t *c = crash_last();
    static char meta[4096];
    char md_run[33], md_img[33];
    cd_md5_file("/proc/self/exe", md_run);
    cd_md5_file(g_opts.image, md_img);
    int k = 0;
    k += snprintf(meta + k, sizeof meta - k, "time: %lld\nreason: %s\ndetail: %s\n", c->time, crash_kind_title(c->kind),
                  c->what);
    if (c->has_addr) k += snprintf(meta + k, sizeof meta - k, "address: %08x\n", c->addr);
    k += snprintf(meta + k, sizeof meta - k, "task: %s\nexit_code: %d\n", c->task[0] ? c->task : "-", c->exit_code);
    if (c->has_regs) {
        k += snprintf(meta + k, sizeof meta - k, "regs:");
        for (int i = 0; i < 16; i++) k += snprintf(meta + k, sizeof meta - k, " %08x", c->r.r[i]);
        k += snprintf(meta + k, sizeof meta - k, "\ncpsr: %08x\npc_func: %s\nlr_func: %s\n", c->r.cpsr, c->pc_func,
                      c->lr_func);
    }
    k += snprintf(meta + k, sizeof meta - k,
                  "vcpsr: %08x\ncp15: sctlr %08x ttbr %08x dacr %08x dfsr %08x ifsr %08x far %08x dtcm %08x itcm %08x "
                  "fcse %08x\nrunner_md5: %s\nimage: %s\nimage_md5: %s\nhle: %s\nreport: %s.txt\n",
                  vcpu.cpsr, cp15.sctlr, cp15.ttbr, cp15.dacr, cp15.dfsr, cp15.ifsr, cp15.far, cp15.dtcm, cp15.itcm,
                  cp15.fcse, md_run, g_opts.image ? g_opts.image : "-", md_img, g_opts.hle_tsv ? g_opts.hle_tsv : "-",
                  dump_path);
    /* the dump path ends in .ram.gz: report = base.txt */
    char *rp = strstr(meta, ".ram.gz.txt");
    if (rp) memmove(rp, rp + 7, strlen(rp + 7) + 1);
    /* small, most useful regions first: a dump cut short (Exit pressed, time limit) keeps them */
    cd_region_t rg[12];
    int n = 0;
    rg[n++] = (cd_region_t){ "itcm", ITCM_BASE, ITCM_SIZE, itcm_shadow };
    if (lowshadow_limit > DTCM_BASE) rg[n++] = (cd_region_t){ "dtcm", DTCM_BASE, DTCM_SIZE, itcm_shadow + ITCM_SIZE };
    else rg[n++] = (cd_region_t){ "dtcm", DTCM_BASE, DTCM_SIZE, NULL };
    rg[n++] = (cd_region_t){ "sram", SRAM_BASE, SRAM_SIZE, NULL };
    rg[n++] = (cd_region_t){ "sdram", SDRAM_BASE, SDRAM_SIZE, NULL };
    rg[n++] = (cd_region_t){ "a9", A9_BASE, A9_SIZE, NULL };
    rg[n++] = (cd_region_t){ "host", 0x0F000000u, 0x00100000u, NULL };
    rg[n++] = (cd_region_t){ "vmwin", VMWIN_BASE, VMWIN_SIZE, NULL };
    for (int i = 0; i < EXTHP_NAR; i++)
        if (exthp_sz[i]) rg[n++] = (cd_region_t){ i ? "exthp1" : "exthp0", exthp_lo[i], exthp_sz[i], NULL };
    char tmp[620];
    snprintf(tmp, sizeof tmp, "%s.part", dump_path);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        snprintf(dump_msg, sizeof dump_msg, "%s", strerror(errno));
        LOGW("crash", "memory dump %s: %s", tmp, dump_msg);
        dump_state = CD_FAILED;
        return NULL;
    }
    uint64_t raw = 0, gz = 0;
    int err = crashdump_write_fd(fd, rg, n, meta, &raw, &gz);
    if (!err && fsync(fd)) err = -errno;
    close(fd);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double s = (double)(t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) / 1e9;
    if (err || rename(tmp, dump_path)) {
        snprintf(dump_msg, sizeof dump_msg, "%s", strerror(err ? -err : errno));
        LOGW("crash", "memory dump %s failed: %s (%s kept if any)", dump_path, dump_msg, tmp);
        dump_state = CD_FAILED;
    } else {
        if (cd_partial)
            LOGW("crash", "memory dump saved PARTIAL (stopped early: %.1f of %.1f MB): %s (-> %.1f MB, %.1f s)",
                 cd_done / 1048576.0, cd_total / 1048576.0, dump_path, gz / 1048576.0, s);
        else
            LOGW("crash", "memory dump saved: %s (%.1f MB of pages -> %.1f MB, %.1f s; tools/el71dump.py)", dump_path,
                 raw / 1048576.0, gz / 1048576.0, s);
        dump_state = cd_partial ? CD_PARTIAL : CD_SAVED;
    }
    char dir[600];
    snprintf(dir, sizeof dir, "%s", dump_path);
    char *sl = strrchr(dir, '/');
    if (sl) { *sl = 0; prune(dir[0] ? dir : "/", dumps_keep()); }
    return NULL;
}

void crashdump_start(const char *base, bool background)
{
    int keep = dumps_keep();
    if (keep <= 0 || dump_state) return;
    snprintf(dump_path, sizeof dump_path, "%s.ram.gz", base);
    char dir[600];
    snprintf(dir, sizeof dir, "%s", dump_path);
    char *sl = strrchr(dir, '/');
    if (sl) *sl = 0; else snprintf(dir, sizeof dir, ".");
    struct statvfs v;
    if (!statvfs(dir[0] ? dir : "/", &v)) {
        unsigned long long fr = (unsigned long long)v.f_bavail * v.f_frsize;
        if (fr < (64ull << 20)) {
            snprintf(dump_msg, sizeof dump_msg, "only %llu MB free", fr >> 20);
            LOGW("crash", "memory dump skipped: only %llu MB free in %s (need 64 MB)", fr >> 20, dir);
            dump_state = CD_SKIPPED;
            return;
        }
    }
    dump_state = CD_RUNNING;
    if (background && !pthread_create(&dump_thr, NULL, dump_main, NULL)) return;
    dump_main(NULL);
}

int crashdump_status(char *buf, size_t n)
{
    int st = dump_state;
    const char *f = strrchr(dump_path, '/');
    f = f ? f + 1 : dump_path;
    switch (st) {
    case CD_RUNNING: {
        uint64_t t = cd_total, d = cd_done;
        if (t) snprintf(buf, n, "Saving memory dump... %d%%", (int)(d * 100 / t));
        else snprintf(buf, n, "Saving memory dump...");
        break;
    }
    case CD_SAVED: snprintf(buf, n, "Dump saved: %s", f); break;
    case CD_PARTIAL: snprintf(buf, n, "Dump saved (partial %d%%): %s", cd_total ? (int)(cd_done * 100 / cd_total) : 0, f);
        break;
    case CD_FAILED: snprintf(buf, n, "Memory dump failed: %s", dump_msg); break;
    case CD_SKIPPED: snprintf(buf, n, "Memory dump skipped: %s", dump_msg); break;
    default: if (n) buf[0] = 0; break;
    }
    return st;
}

bool crashdump_wait(int max_ms, void (*tick)(void))
{
    if (dump_state != CD_RUNNING) return true;
    struct timespec ts0, ts;
    clock_gettime(CLOCK_MONOTONIC, &ts0);
    for (;;) {
        if (dump_state != CD_RUNNING) return true;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        long ms = (ts.tv_sec - ts0.tv_sec) * 1000 + (ts.tv_nsec - ts0.tv_nsec) / 1000000;
        if (ms >= max_ms) break;
        if (tick) tick();
        struct timespec sl = { 0, 50 * 1000000L };
        nanosleep(&sl, NULL);
    }
    /* time is up: cut the dump where it is (the gzip is closed properly; header lists all runs, the data stops) */
    LOGW("crash", "memory dump still running after %d ms: stopping it, keeping a partial dump", max_ms);
    cd_abort = 1;
    for (int i = 0; i < 200 && dump_state == CD_RUNNING; i++) {   /* <= 10 s for the last chunk + fsync */
        if (tick) tick();
        struct timespec sl = { 0, 50 * 1000000L };
        nanosleep(&sl, NULL);
    }
    if (dump_state == CD_RUNNING) {
        LOGW("crash", "memory dump did not stop: exiting anyway (%s.part may be left)", dump_path);
        return false;
    }
    return true;
}
