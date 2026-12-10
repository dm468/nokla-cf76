/* dev/rsvc_inflate.c — bounded inflate (RFC 1951) with zlib (1950) / gzip (1952) wrappers for runner services
 * (RSVC_CPU_INFLATE).  Plain host memory only (the caller checked / copied the guest buffers).  Canonical Huffman
 * decoding in the style of zlib's puff.c: small, no allocation, never reads past in+in_len or writes past
 * out+out_cap (-RSVC_ENOSPC). */
#include <string.h>
#include "rsvc.h"

typedef struct {
    const uint8_t *in;
    uint32_t in_len, ip;
    uint32_t bitbuf;
    int bitcnt;
    uint8_t *out;
    uint32_t cap, op;
    int err;                    /* 0, -RSVC_EBADMSG, -RSVC_ENOSPC */
} st_t;

typedef struct { int16_t count[16]; int16_t sym[320]; } huff_t;

static int bits(st_t *s, int need)
{
    uint32_t v = s->bitbuf;
    while (s->bitcnt < need) {
        if (s->ip >= s->in_len) { s->err = -RSVC_EBADMSG; return 0; }
        v |= (uint32_t)s->in[s->ip++] << s->bitcnt;
        s->bitcnt += 8;
    }
    s->bitbuf = v >> need;
    s->bitcnt -= need;
    return (int)(v & ((1u << need) - 1));
}

static int decode(st_t *s, const huff_t *h)
{
    int code = 0, first = 0, index = 0;
    for (int len = 1; len < 16; len++) {
        code |= bits(s, 1);
        if (s->err) return -1;
        int count = h->count[len];
        if (code - count < first) return h->sym[index + (code - first)];
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    s->err = -RSVC_EBADMSG;
    return -1;
}

static int construct(huff_t *h, const int16_t *length, int n)
{
    int16_t offs[16];
    memset(h->count, 0, sizeof h->count);
    for (int i = 0; i < n; i++) h->count[length[i]]++;
    if (h->count[0] == n) return 0;
    int left = 1;
    for (int len = 1; len < 16; len++) {
        left <<= 1;
        left -= h->count[len];
        if (left < 0) return -1;
    }
    offs[1] = 0;
    for (int len = 1; len < 15; len++) offs[len + 1] = offs[len] + h->count[len];
    for (int i = 0; i < n; i++) if (length[i]) h->sym[offs[length[i]]++] = (int16_t)i;
    return left;
}

static const int16_t lbase[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258 };
static const int16_t lext[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
static const int16_t dbase[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073,
                                   4097, 6145, 8193, 12289, 16385, 24577 };
static const int16_t dext[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };

static int codes(st_t *s, const huff_t *lc, const huff_t *dc)
{
    for (;;) {
        int sym = decode(s, lc);
        if (s->err) return s->err;
        if (sym < 256) {
            if (s->op >= s->cap) return s->err = -RSVC_ENOSPC;
            s->out[s->op++] = (uint8_t)sym;
        } else if (sym == 256) {
            return 0;
        } else {
            sym -= 257;
            if (sym >= 29) return s->err = -RSVC_EBADMSG;
            uint32_t len = (uint32_t)(lbase[sym] + bits(s, lext[sym]));
            int ds = decode(s, dc);
            if (s->err) return s->err;
            if (ds < 0 || ds >= 30) return s->err = -RSVC_EBADMSG;
            uint32_t dist = (uint32_t)(dbase[ds] + bits(s, dext[ds]));
            if (s->err) return s->err;
            if (dist > s->op) return s->err = -RSVC_EBADMSG;
            if (len > s->cap - s->op) return s->err = -RSVC_ENOSPC;
            uint8_t *o = s->out + s->op;
            for (uint32_t i = 0; i < len; i++) o[i] = o[(int32_t)i - (int32_t)dist];
            s->op += len;
        }
    }
}

static int stored(st_t *s)
{
    s->bitbuf = 0;
    s->bitcnt = 0;
    if (s->ip + 4 > s->in_len) return s->err = -RSVC_EBADMSG;
    uint32_t len = s->in[s->ip] | s->in[s->ip + 1] << 8, nlen = s->in[s->ip + 2] | s->in[s->ip + 3] << 8;
    s->ip += 4;
    if (len != (~nlen & 0xFFFF)) return s->err = -RSVC_EBADMSG;
    if (s->ip + len > s->in_len) return s->err = -RSVC_EBADMSG;
    if (len > s->cap - s->op) return s->err = -RSVC_ENOSPC;
    memcpy(s->out + s->op, s->in + s->ip, len);
    s->ip += len;
    s->op += len;
    return 0;
}

static int fixed(st_t *s)
{
    static huff_t lc, dc;
    static int built;
    if (!built) {
        int16_t l[288];
        int i = 0;
        for (; i < 144; i++) l[i] = 8;
        for (; i < 256; i++) l[i] = 9;
        for (; i < 280; i++) l[i] = 7;
        for (; i < 288; i++) l[i] = 8;
        construct(&lc, l, 288);
        for (i = 0; i < 30; i++) l[i] = 5;
        construct(&dc, l, 30);
        __atomic_store_n(&built, 1, __ATOMIC_RELEASE);      /* same tables from any thread: benign */
    }
    return codes(s, &lc, &dc);
}

static int dynamic(st_t *s)
{
    static const uint8_t order[19] = { 16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15 };
    int16_t lengths[320];
    huff_t lc, dc;
    int nlen = bits(s, 5) + 257, ndist = bits(s, 5) + 1, ncode = bits(s, 4) + 4;
    if (s->err) return s->err;
    if (nlen > 286 || ndist > 30) return s->err = -RSVC_EBADMSG;
    int i;
    for (i = 0; i < ncode; i++) lengths[order[i]] = (int16_t)bits(s, 3);
    for (; i < 19; i++) lengths[order[i]] = 0;
    if (s->err) return s->err;
    if (construct(&lc, lengths, 19) != 0) return s->err = -RSVC_EBADMSG;
    for (i = 0; i < nlen + ndist;) {
        int sym = decode(s, &lc);
        if (s->err) return s->err;
        if (sym < 16) { lengths[i++] = (int16_t)sym; continue; }
        int len = 0, rep;
        if (sym == 16) {
            if (!i) return s->err = -RSVC_EBADMSG;
            len = lengths[i - 1];
            rep = 3 + bits(s, 2);
        } else if (sym == 17) rep = 3 + bits(s, 3);
        else rep = 11 + bits(s, 7);
        if (s->err) return s->err;
        if (i + rep > nlen + ndist) return s->err = -RSVC_EBADMSG;
        while (rep--) lengths[i++] = (int16_t)len;
    }
    if (!lengths[256]) return s->err = -RSVC_EBADMSG;
    int e = construct(&lc, lengths, nlen);
    if (e < 0 || (e > 0 && nlen - lc.count[0] != 1)) return s->err = -RSVC_EBADMSG;
    e = construct(&dc, lengths + nlen, ndist);
    if (e < 0 || (e > 0 && ndist - dc.count[0] != 1)) return s->err = -RSVC_EBADMSG;
    return codes(s, &lc, &dc);
}

int rsvc_inflate(const uint8_t *in, uint32_t in_len, uint8_t *out, uint32_t out_cap, int format, uint32_t *out_len,
                 uint32_t *in_used)
{
    st_t s = { .in = in, .in_len = in_len, .out = out, .cap = out_cap };
    *out_len = *in_used = 0;
    if (format == RSVC_INFLATE_ZLIB) {
        if (in_len < 2 || (in[0] & 0x0F) != 8 || ((in[0] << 8) | in[1]) % 31 || (in[1] & 0x20)) return -RSVC_EBADMSG;
        s.ip = 2;
    } else if (format == RSVC_INFLATE_GZIP) {
        if (in_len < 10 || in[0] != 0x1F || in[1] != 0x8B || in[2] != 8) return -RSVC_EBADMSG;
        uint8_t fl = in[3];
        uint32_t k = 10;
        if (fl & 4) { if (k + 2 > in_len) return -RSVC_EBADMSG; k += 2 + (in[k] | in[k + 1] << 8); }
        if (fl & 8) { while (k < in_len && in[k]) k++; k++; }
        if (fl & 16) { while (k < in_len && in[k]) k++; k++; }
        if (fl & 2) k += 2;
        if (k > in_len) return -RSVC_EBADMSG;
        s.ip = k;
    } else if (format != RSVC_INFLATE_RAW) return -RSVC_EINVAL;
    int last;
    do {
        last = bits(&s, 1);
        int type = bits(&s, 2);
        if (s.err) break;
        if (type == 0) stored(&s);
        else if (type == 1) fixed(&s);
        else if (type == 2) dynamic(&s);
        else s.err = -RSVC_EBADMSG;
    } while (!s.err && !last);
    *out_len = s.op;
    if (s.err) return s.err;
    uint32_t end = s.ip;                                       /* the partial byte holding the last bits counts as used */
    if (format == RSVC_INFLATE_ZLIB) end += 4;                 /* Adler-32 (not checked: the caller wants speed) */
    else if (format == RSVC_INFLATE_GZIP) end += 8;            /* CRC-32 + ISIZE */
    *in_used = end <= in_len ? end : in_len;
    return 0;
}
