/* tests/test_hostnet.c — hostnet receive path under a flood (2026-12-09, crash "fast.com in the ELF browser":
 * the firmware's GBS message pool filled with per-segment socket notifications -> SExit A009429A).
 * A local TCP server sends a long pseudo-random stream as fast as it can; a simulated guest drives hostnet's HLE
 * slots (hn_tx/hn_rx/hn_ctl) exactly like netfw: one poll per 4.6 ms tick, up to 16 frames per poll, a minimal TCP
 * client (in-order only, cumulative ACKs, 16 KB window).  The guest's app is modelled on the GBS pool counter
 * (A8DF6108+0x38, what gbs_pool_in_use() reads): every data segment costs NOTIFY_BLOCKS blocks (ENIP DATA_READ +
 * helper translation + SUBPROC), a slow app frees DRAIN_PER_TICK blocks per tick.
 * Without back-pressure the pool runs past its 500 blocks (= SExit on the phone); with it the pool stays at the hold
 * mark and the whole stream arrives intact and in order.  `make test TESTS=hostnet_flood` */
#define _GNU_SOURCE
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <pthread.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "test.h"
#include "hle.h"
#include "mem.h"
#include "cpu_regs.h"

void hostnet_set_gbs_hold(unsigned hi, unsigned lo);

#define POOL_IN_USE 0xA8DF6140u         /* GBS_POOL + 0x38 */
#define POOL_BASE 60u                   /* normal use */
#define NOTIFY_BLOCKS 3u
#define DRAIN_PER_TICK 4u
#define BURST 16
#define GWIN 16384u
#define G_IP 0x0207A8C0u                /* 192.168.7.2, network order */

static uint8_t pat(uint32_t i) { uint32_t x = i * 2654435761u; return (uint8_t)(x >> 13 ^ x >> 24); }

typedef struct { int lfd; uint32_t len; } srv_t;
static void *srv_thread(void *a)
{
    srv_t *s = a;
    int fd = accept(s->lfd, NULL, NULL);
    if (fd < 0) return NULL;
    uint8_t b[16384];
    for (uint32_t o = 0; o < s->len;) {
        uint32_t n = s->len - o < sizeof b ? s->len - o : sizeof b;
        for (uint32_t i = 0; i < n; i++) b[i] = pat(o + i);
        ssize_t w = send(fd, b, n, MSG_NOSIGNAL);
        if (w <= 0) break;
        o += (uint32_t)w;
    }
    close(fd);
    return NULL;
}

static uint32_t slot(int n, uint32_t a0, uint32_t a1)
{
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = a0; r.r[1] = a1;
    ((hle_fn)hle_slot_fn[n])(&r);
    return r.r[0];
}

static void put16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = (uint8_t)v; }
static void put32(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = (uint8_t)v; }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

/* guest -> host TCP segment (hostnet does not check guest checksums) */
static void g_send(uint16_t gport, uint32_t rip, uint16_t rport, uint8_t flags, uint32_t seq, uint32_t ack, int mss)
{
    static uint8_t f[80];
    memset(f, 0, sizeof f);
    f[0] = 0;
    memcpy(f + 1, "\2\0\0\0\0\1", 6); memcpy(f + 7, "\2\0\0\0\0\2", 6);
    put16(f + 13, 0x0800);
    uint8_t *ip = f + 15, *t = ip + 20;
    size_t hl = mss ? 24 : 20;
    ip[0] = 0x45; put16(ip + 2, (uint16_t)(20 + hl)); ip[8] = 64; ip[9] = 6;
    uint32_t gip = G_IP; memcpy(ip + 12, &gip, 4); memcpy(ip + 16, &rip, 4);
    put16(t, gport); put16(t + 2, rport); put32(t + 4, seq); put32(t + 8, ack);
    t[12] = (uint8_t)(hl / 4) << 4; t[13] = flags; put16(t + 14, GWIN);
    if (mss) { t[20] = 2; t[21] = 4; put16(t + 22, 1460); }
    CHECK_EQ(slot(400, (uint32_t)(uintptr_t)f, (uint32_t)(15 + 20 + hl)), 1);
}

typedef struct {
    unsigned pool_peak, segs, dups, ticks, held_ticks;
    uint32_t got;
    int fin, bad;
} run_t;

/* one download of len bytes; stops after max_ticks or when the pool passes 500 blocks (the phone's SExit) */
static void download(uint16_t gport, uint32_t len, unsigned max_ticks, run_t *o)
{
    memset(o, 0, sizeof *o);
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
    socklen_t sl = sizeof sa;
    CHECK(bind(lfd, (struct sockaddr *)&sa, sizeof sa) == 0 && listen(lfd, 1) == 0 &&
          getsockname(lfd, (struct sockaddr *)&sa, &sl) == 0);
    srv_t sv = { lfd, len };
    pthread_t th;
    pthread_create(&th, NULL, srv_thread, &sv);
    uint32_t rip = sa.sin_addr.s_addr;
    uint16_t rport = ntohs(sa.sin_port);
    volatile uint32_t *pool = (volatile uint32_t *)(uintptr_t)POOL_IN_USE;
    *pool = POOL_BASE;

    uint32_t iss = 1000, nxt = 0, base = 0;     /* nxt: next host seq expected */
    int est = 0;
    static uint8_t fr[1600];
    g_send(gport, rip, rport, 0x02, iss, 0, 1);
    for (unsigned tick = 0; tick < max_ticks && !o->fin; tick++) {
        usleep(4600);
        o->ticks++;
        *pool = *pool > POOL_BASE + DRAIN_PER_TICK ? *pool - DRAIN_PER_TICK : POOL_BASE;
        int acks = 0, held = 1;
        for (int k = 0; k < BURST; k++) {
            uint32_t n = slot(401, (uint32_t)(uintptr_t)fr, sizeof fr);
            if (!n) break;
            held = 0;
            if (n < 15 + 40 || get16(fr + 13) != 0x0800 || fr[15 + 9] != 6) continue;
            const uint8_t *ip = fr + 15, *t = ip + 20;
            size_t tot = get16(ip + 2), hl = (size_t)(t[12] >> 4) * 4, dl = tot - 20 - hl;
            uint8_t fl = t[13];
            uint32_t seq = get32(t + 4);
            if (get16(t + 2) != gport) continue;
            if ((fl & 0x12) == 0x12) {          /* SYN|ACK */
                if (!est) { est = 1; nxt = base = seq + 1; }
                g_send(gport, rip, rport, 0x10, iss + 1, nxt, 0);
                continue;
            }
            if (!est) continue;
            if (dl) {
                if (seq != nxt) { o->dups++; acks++; continue; }
                const uint8_t *d = t + hl;
                for (size_t i = 0; i < dl; i++) if (d[i] != pat(nxt - base + (uint32_t)i)) o->bad++;
                nxt += (uint32_t)dl; o->got += (uint32_t)dl; o->segs++; acks++;
                *pool += NOTIFY_BLOCKS;         /* ENIP_SOCK_DATA_READ -> helper -> MMI -> SUBPROC */
                if (*pool > o->pool_peak) o->pool_peak = *pool;
            }
            if ((fl & 0x01) && seq + (uint32_t)dl == nxt) { nxt++; o->fin = 1; acks++; }
        }
        if (held && est && o->got < len) o->held_ticks++;
        if (acks) g_send(gport, rip, rport, 0x10, iss + 1, nxt, 0);
        if (o->pool_peak > 500) break;          /* the firmware would have stopped here */
    }
    g_send(gport, rip, rport, 0x14, iss + 1, nxt, 0);  /* RST: hostnet drops the flow */
    shutdown(lfd, SHUT_RDWR);
    pthread_join(th, NULL);
    close(lfd);
    *pool = 0;
}

TEST(hostnet_flood_gbs_backpressure)
{
    if (!mem_writable(POOL_IN_USE, 4)) { printf("  (no SDRAM at %08x: skipped)\n", POOL_IN_USE); return; }
    CHECK_EQ(slot(402, 0, 0), 1);               /* hn_ctl UP: starts the net thread */
    run_t a, b;

    hostnet_set_gbs_hold(0, 0);                 /* before: no back-pressure */
    download(41001, 4u << 20, 3000, &a);
    printf("  no hold:   %u segments, %u B in %u ticks, pool peak %u blocks%s\n", a.segs, a.got, a.ticks, a.pool_peak,
           a.pool_peak > 500 ? " -> pool exhausted (SExit on the phone)" : "");
    CHECK(a.pool_peak > 500);

    hostnet_set_gbs_hold(200, 120);             /* after: the runner's default */
    const uint32_t len = 1u << 20;
    download(41002, len, 20000, &b);
    printf("  hold 200:  %u segments, %u B in %u ticks (%u polls held), pool peak %u blocks, %u out-of-order/dup, "
           "%d bad bytes, fin %d\n", b.segs, b.got, b.ticks, b.held_ticks, b.pool_peak, b.dups, b.bad, b.fin);
    CHECK(b.pool_peak <= 200 + NOTIFY_BLOCKS);
    CHECK(b.held_ticks > 0);
    CHECK_EQ(b.got, len);
    CHECK_EQ(b.bad, 0);
    CHECK(b.fin);
    CHECK_EQ(b.dups, 0);                        /* no retransmits while held */
}
