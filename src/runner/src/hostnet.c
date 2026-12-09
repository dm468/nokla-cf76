/* hostnet.c — internet for EL71 through the host's network (task "internet", 2026-12-06).
 *
 * Guest side: netfw/ (bt-pan-fw copy, built into the image via patches/vkp.list): the firmware's own TCP/IP
 * stack (ENIP) gets an IP driver + LMAN context exactly as with Bluetooth PAN; only the BT transport is replaced
 * by netfw/src/core/hostlink.c, which calls three HLE slots (fixed numbers, no hle.tsv rows):
 *   slot 400 hn_tx(frame, len)  -> 1      one BNEP general frame (type 0, Ethernet header, payload) guest -> host
 *   slot 401 hn_rx(buf, max)    -> len|0  next frame host -> guest (polled from a GBS timer in the BTPAN process)
 *   slot 402 hn_ctl(op, arg)    op 0: -> 1 if the host network is enabled (starts the NAT thread)
 * Host side (this file): a tiny user-space "NAP" — ARP replies for the gateway, and IPv4 NAT through ordinary host
 * sockets (no root, no network config): UDP flows (DNS etc.) and TCP connections terminated here (in-order only,
 * go-back-N retransmit; the guest link is lossless).  ICMP is not forwarded.
 * Guest addresses (netfw static config): phone 192.168.7.2, gateway 192.168.7.1, DNS 8.8.8.8 / 1.1.1.1.
 * Env: EL71_NET=0 disables (hn_ctl says down -> netfw's session fails and retries every 10 s);
 *      EL71_NET_DNS=a.b.c.d redirects every UDP/53 packet to that server; EL71_NET_LOG=0 stops logging every flow.
 * Thread "net" does all socket work; the guest thread only copies frames into/out of two locked queues.
 *
 * Back-pressure on the firmware's GBS message pool (2026-12-09, crash "fast.com in the ELF browser", SExit A009429A in
 * T_ICL0): ENIP posts one ENIP_SOCK_DATA_READ per received segment to the socket's owner; an ElfPack elf gets it via
 * the helper (0x440A) -> MMI (MSG_HELPER_TRANSLATOR) and typically answers with a SUBPROC back into the helper
 * (the browser: op_net -> plat_net_event + a whole br_poll, TLS included).  Nothing in that chain is flow-controlled
 * (the socket's TCP window stays open: the app reads in its poll, the notifications are just triggers), and the 500-block
 * pool is shared by the whole firmware.  On GPRS that is ~10 segments/s; this link delivers thousands per second,
 * the helper falls behind, the queued notifications fill the pool (864 SUBPROC blocks from MMI at the crash) and the
 * next allocation anywhere is a fatal SExit.  So hn_rx() holds frames back while the pool is above GBS_HOLD_HI blocks
 * and resumes below GBS_HOLD_LO (checked per frame): no new segments -> no new notifications -> the backlog drains;
 * TCP waits meanwhile (the unacked data stays under GUEST_INFLIGHT, retransmit timers are paused while held, so no
 * duplicate frames pile up and no flow hits the retransmit limit).  Normal use keeps 60-90 blocks in use.
 * Env EL71_NET_GBS_HOLD=HI[:LO] (0 = off). */
#define _GNU_SOURCE
#include "el71.h"
#include "log.h"
#include "hle.h"
#include "dev.h"
#include "ipc.h"
#include "timers.h"
#include "fsimport.h"
#include "gbsdiag.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define HN_SLOT_TX 400
#define HN_SLOT_RX 401
#define HN_SLOT_CTL 402

#define FRAME_MAX 1600
#define RXQ_MAX 512
#define BNEP_HDR 15            /* type + dst + src + ethertype */
#define MTU 1500
#define MSS_HOST 1460
#define SBUF 65536             /* per TCP flow: host data not yet acked by the guest */
#define NFLOW 64

typedef struct frame { struct frame *next; uint16_t len; uint8_t d[FRAME_MAX]; } frame_t;
typedef struct { frame_t *head, *tail; int n; } fq_t;

static pthread_mutex_t q_mu = PTHREAD_MUTEX_INITIALIZER;
static fq_t txq, rxq;
static int wake_fd[2] = {-1, -1};
static int net_on = -1, net_started, net_log;
static uint32_t dns_override;          /* network order, 0 = none */
static uint16_t redir_port, redir_to_port;   /* EL71_NET_REDIR=PORT=a.b.c.d:PORT (tests): TCP to PORT -> there */
static uint32_t redir_to_ip;
static uint8_t guest_mac[6] = {2, 0, 0, 0, 0, 2};
static const uint8_t gw_mac[6] = {2, 0, 0, 0, 0, 1};
static uint32_t guest_ip;              /* network order, last seen */
static uint64_t st_tx, st_rx, st_txb, st_rxb, st_drop, st_gdrop;
static volatile uint64_t last_poll_ns;      /* guest's last hn_rx call (a dead receive poll shows here) */
#define GBS_HOLD_HI 200u                        /* pool blocks in use: stop giving frames to the guest ... */
#define GBS_HOLD_LO 120u                        /* ... until it is back at or below this */
static unsigned gbs_hold_hi = GBS_HOLD_HI, gbs_hold_lo = GBS_HOLD_LO;
static volatile int rx_held;                    /* guest thread: frames held back (net thread: pause retransmits) */
static uint64_t rx_held_since, st_hold_ns, st_holds, st_held_polls;
static unsigned st_hold_peak;
static int poll_warned;
static uint32_t gst[6];                         /* netfw's last status (hn_ctl op 4, every 5 s) */
static uint64_t gst_ns;
static void gst_line(char *b, size_t n)
{
    snprintf(b, n, "netfw %.0f s ago: polls %u, frames taken %u (runner gave %llu), ip in %u B out %u B, module flags %02x, registered %u",
             gst_ns ? (host_now_ns() - gst_ns) / 1e9 : -1.0, gst[0], gst[1], (unsigned long long)st_rx, gst[2], gst[3],
             gst[4], gst[5]);
}

static void fq_push(fq_t *q, frame_t *f) { f->next = NULL; if (q->tail) q->tail->next = f; else q->head = f; q->tail = f; q->n++; }
static frame_t *fq_pop(fq_t *q) { frame_t *f = q->head; if (f) { q->head = f->next; if (!q->head) q->tail = NULL; q->n--; } return f; }

/* ------------------------------------------------------------------ checksums / packet building */
static uint32_t csum_add(uint32_t s, const void *p, size_t n)
{
    const uint8_t *b = p;
    for (; n > 1; n -= 2, b += 2) s += (uint32_t)b[0] << 8 | b[1];
    if (n) s += (uint32_t)b[0] << 8;
    return s;
}
static uint16_t csum_fin(uint32_t s) { while (s >> 16) s = (s & 0xFFFF) + (s >> 16); return (uint16_t)~s; }
static void put16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = (uint8_t)v; }
static void put32(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = (uint8_t)v; }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

static void rx_enqueue(frame_t *f)
{
    pthread_mutex_lock(&q_mu);
    if (rxq.n >= RXQ_MAX) { st_drop++; pthread_mutex_unlock(&q_mu); free(f); return; }
    fq_push(&rxq, f);
    st_rx++; st_rxb += f->len;
    pthread_mutex_unlock(&q_mu);
}

/* IPv4 packet to the guest: l4 already filled at f->d + BNEP_HDR + 20, l4len bytes; computes both checksums */
static void send_ip(frame_t *f, uint8_t proto, uint32_t src, uint32_t dst, size_t l4len)
{
    static uint16_t ip_id;
    uint8_t *e = f->d, *ip = e + BNEP_HDR, *l4 = ip + 20;
    e[0] = 0;
    memcpy(e + 1, guest_mac, 6);
    memcpy(e + 7, gw_mac, 6);
    put16(e + 13, 0x0800);
    ip[0] = 0x45; ip[1] = 0;
    put16(ip + 2, (uint16_t)(20 + l4len));
    put16(ip + 4, ++ip_id);
    put16(ip + 6, 0x4000);
    ip[8] = 64; ip[9] = proto;
    put16(ip + 10, 0);
    memcpy(ip + 12, &src, 4);
    memcpy(ip + 16, &dst, 4);
    put16(ip + 10, csum_fin(csum_add(0, ip, 20)));
    uint32_t s = csum_add(0, ip + 12, 8);
    s += proto + (uint32_t)l4len;
    int off = proto == 6 ? 16 : 6;
    put16(l4 + off, 0);
    uint16_t c = csum_fin(csum_add(s, l4, l4len));
    if (proto == 17 && !c) c = 0xFFFF;
    put16(l4 + off, c);
    f->len = (uint16_t)(BNEP_HDR + 20 + l4len);
    rx_enqueue(f);
}

/* ------------------------------------------------------------------ flows */
enum { T_CONNECTING = 1, T_SYNRCVD, T_EST };
typedef struct flow {
    int used, fd, tcp, state;
    uint32_t gip, rip;              /* network order: guest ip, remote ip */
    uint16_t gport, rport;          /* host order */
    uint64_t last;                  /* ns, any activity */
    /* TCP */
    uint32_t g_next;                /* next seq expected from the guest */
    uint32_t h_iss, h_una, h_nxt;   /* our seq space */
    uint32_t h_max;                 /* highest seq sent so far (+1 for a FIN): acks up to here are valid */
    unsigned dupacks;
    uint32_t g_win; uint16_t g_mss;
    uint8_t *sbuf; uint32_t slen;   /* bytes from h_una (+1 if SYN still unacked: never, SYN acked before data) */
    int host_eof, fin_sent, guest_fin;
    uint64_t rto_at; unsigned rto_ms;
    uint64_t t0;                    /* ns, SYN from the guest */
    uint64_t bytes_in, bytes_out, retx;   /* host->guest acked, guest->host, go-back-N rounds */
} flow_t;
static flow_t flows[NFLOW];
static int out_kick;                    /* an ACK freed guest buffers: tcp_output() for every flow */
static volatile int guest_dropped;      /* hn_ctl op 2 (guest thread) -> net thread: retransmit soon */
#define RTO_MS 300u                     /* first retransmit timeout (the guest link answers in ~10-50 ms) */

static uint64_t now_ns(void) { return host_now_ns(); }

static const char *ipstr(uint32_t ip, char *b) { inet_ntop(AF_INET, &ip, b, 16); return b; }

static void flow_free(flow_t *fl, const char *why)
{
    if (net_log) {
        char a[16];
        if (fl->tcp)
            LOGI("net", "tcp %u %s:%u closed (%s): %llu B in, %llu B out, %.2f s, %llu retransmits", fl->gport,
                 ipstr(fl->rip, a), fl->rport, why, (unsigned long long)fl->bytes_in, (unsigned long long)fl->bytes_out,
                 (now_ns() - fl->t0) / 1e9, (unsigned long long)fl->retx);
        else LOGI("net", "udp %s:%u closed (%s)", ipstr(fl->rip, a), fl->rport, why);
    }
    if (fl->fd >= 0) close(fl->fd);
    free(fl->sbuf);
    memset(fl, 0, sizeof *fl);
    fl->fd = -1;
}

static flow_t *flow_find(int tcp, uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport)
{
    for (int i = 0; i < NFLOW; i++) {
        flow_t *f = &flows[i];
        if (f->used && f->tcp == tcp && f->gport == gport && f->rport == rport && f->rip == rip && f->gip == gip) return f;
    }
    return NULL;
}

static flow_t *flow_new(void)
{
    flow_t *old = NULL;
    for (int i = 0; i < NFLOW; i++) {
        if (!flows[i].used) { flows[i].used = 1; flows[i].fd = -1; return &flows[i]; }
        if (!old || flows[i].last < old->last) old = &flows[i];
    }
    flow_free(old, "table full");
    old->used = 1;
    return old;
}

/* TCP segment to the guest */
static void tcp_send(flow_t *fl, uint8_t flags, uint32_t seq, const uint8_t *data, size_t n, int mss_opt)
{
    frame_t *f = malloc(sizeof *f);
    if (!f) return;
    uint8_t *t = f->d + BNEP_HDR + 20;
    size_t hl = mss_opt ? 24 : 20;
    put16(t, fl->rport); put16(t + 2, fl->gport);
    put32(t + 4, seq); put32(t + 8, (flags & 0x10) ? fl->g_next : 0);
    t[12] = (uint8_t)(hl / 4) << 4; t[13] = flags;
    put16(t + 14, 65535);
    put16(t + 18, 0);
    if (mss_opt) { t[20] = 2; t[21] = 4; put16(t + 22, MSS_HOST); }
    if (n) memcpy(t + hl, data, n);
    send_ip(f, 6, fl->rip, fl->gip, hl + n);
}

static void tcp_rst_reply(uint32_t gip, uint16_t gport, uint32_t rip, uint16_t rport, uint32_t seq, uint32_t ack)
{
    flow_t tmp = { .gip = gip, .gport = gport, .rip = rip, .rport = rport, .g_next = ack };
    tcp_send(&tmp, 0x14, seq, NULL, 0, 0);   /* RST|ACK */
}

/* Bytes in flight to the guest over all flows. The guest's receive buffers come from one ENIP pool
 * (netfw: pool 5 at quota 600 = 30000 B, bt_pan_netif.c) while every socket offers a ~16.5 KB window:
 * two or three flows at full window overflow it, the guest drops (hn_ctl op 2) and the flow waits for a
 * retransmit. So the sum stays under GUEST_INFLIGHT (the guest frees a buffer when ENIP takes the packet). */
#define GUEST_INFLIGHT 20000u
static uint32_t inflight_total(void)
{
    uint32_t n = 0;
    for (int i = 0; i < NFLOW; i++)
        if (flows[i].used && flows[i].tcp && flows[i].state == T_EST) n += flows[i].h_nxt - flows[i].h_una;
    return n;
}

/* push host data from h_nxt as far as the guest window (and GUEST_INFLIGHT) allows; FIN after EOF when all sent */
static void tcp_output(flow_t *fl)
{
    if (fl->state != T_EST) return;
    uint32_t sent = fl->h_nxt - fl->h_una;          /* bytes in flight (FIN not counted: only after all data) */
    if (fl->fin_sent) return;
    uint32_t all = sent < fl->slen ? inflight_total() : 0;
    while (sent < fl->slen) {
        uint32_t room = fl->g_win > sent ? fl->g_win - sent : 0;
        uint32_t groom = all < GUEST_INFLIGHT ? GUEST_INFLIGHT - all : 0;
        if (groom < room && !(sent == 0 && groom == 0)) room = groom;   /* one segment per flow always may go */
        if (!room) break;
        uint32_t n = fl->slen - sent;
        if (n > fl->g_mss) n = fl->g_mss;
        if (n > room) n = room;
        tcp_send(fl, 0x18, fl->h_nxt, fl->sbuf + sent, n, 0);   /* PSH|ACK */
        fl->h_nxt += n; sent += n; all += n;
    }
    if (fl->host_eof && sent == fl->slen && !fl->fin_sent) {
        tcp_send(fl, 0x11, fl->h_nxt, NULL, 0, 0);             /* FIN|ACK */
        fl->h_nxt++; fl->fin_sent = 1;
    }
    if ((int32_t)(fl->h_nxt - fl->h_max) > 0) fl->h_max = fl->h_nxt;
    if (fl->h_nxt != fl->h_una && !fl->rto_at) fl->rto_at = now_ns() + (uint64_t)fl->rto_ms * 1000000u;
}

static void tcp_from_guest(uint32_t gip, uint32_t rip, const uint8_t *t, size_t len)
{
    if (len < 20) return;
    uint16_t gport = get16(t), rport = get16(t + 2);
    uint32_t seq = get32(t + 4), ack = get32(t + 8);
    size_t hl = (size_t)(t[12] >> 4) * 4;
    uint8_t fl_ = t[13];
    if (hl < 20 || hl > len) return;
    const uint8_t *data = t + hl;
    size_t n = len - hl;
    flow_t *fl = flow_find(1, gip, gport, rip, rport);

    if (fl_ & 0x04) { if (fl) flow_free(fl, "guest RST"); return; }
    if ((fl_ & 0x12) == 0x02) {                     /* SYN */
        if (fl) {
            if (fl->g_next == seq + 1) { if (fl->state == T_SYNRCVD) tcp_send(fl, 0x12, fl->h_iss, NULL, 0, 1); return; }
            flow_free(fl, "new SYN");
        }
        fl = flow_new();
        fl->tcp = 1; fl->gip = gip; fl->rip = rip; fl->gport = gport; fl->rport = rport;
        fl->g_next = seq + 1; fl->g_win = get16(t + 14); fl->g_mss = 536;
        for (size_t o = 20; o + 1 < hl;) {          /* options: MSS */
            uint8_t k = t[o];
            if (k == 0) break;
            if (k == 1) { o++; continue; }
            uint8_t l = t[o + 1];
            if (l < 2) break;
            if (k == 2 && l == 4 && o + 4 <= hl) fl->g_mss = get16(t + o + 2);
            o += l;
        }
        if (fl->g_mss > MSS_HOST) fl->g_mss = MSS_HOST;
        fl->h_iss = (uint32_t)now_ns() ^ 0x5A5A0000u;
        fl->h_una = fl->h_nxt = fl->h_max = fl->h_iss;
        fl->rto_ms = RTO_MS;
        fl->last = fl->t0 = now_ns();
        fl->sbuf = malloc(SBUF);
        fl->fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fl->fd < 0 || !fl->sbuf) { tcp_rst_reply(gip, gport, rip, rport, 0, seq + 1); flow_free(fl, "socket"); return; }
        int one = 1;
        setsockopt(fl->fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(rport), .sin_addr.s_addr = rip };
        if (redir_port && rport == redir_port) { sa.sin_port = htons(redir_to_port); sa.sin_addr.s_addr = redir_to_ip; }
        fl->state = T_CONNECTING;
        if (connect(fl->fd, (struct sockaddr *)&sa, sizeof sa) < 0 && errno != EINPROGRESS) {
            tcp_rst_reply(gip, gport, rip, rport, 0, seq + 1); flow_free(fl, strerror(errno)); return;
        }
        if (net_log) { char a[16]; LOGI("net", "tcp %u -> %s:%u connecting", gport, ipstr(rip, a), rport); }
        return;
    }
    if (!fl) { if (!(fl_ & 0x01) || n) tcp_rst_reply(gip, gport, rip, rport, ack, seq + (uint32_t)n); return; }
    fl->last = now_ns();
    if (fl->state == T_CONNECTING) return;
    if (fl_ & 0x10) {                               /* ACK */
        uint32_t acked = ack - fl->h_una;
        uint16_t win = get16(t + 14);
        if (fl->state == T_SYNRCVD && ack == fl->h_iss + 1) { fl->state = T_EST; fl->h_una = fl->h_nxt = fl->h_max = ack; acked = 0; fl->retx = 0; }
        else if (fl->state == T_EST && acked && acked <= fl->h_max - fl->h_una) {
            /* up to h_max, not h_nxt: after a go-back-N the guest may ack what it had kept out of order */
            uint32_t data_acked = acked > fl->slen ? fl->slen : acked;   /* the rest acks our FIN */
            memmove(fl->sbuf, fl->sbuf + data_acked, fl->slen - data_acked);
            fl->slen -= data_acked;
            fl->bytes_in += data_acked;
            fl->h_una = ack;
            if ((int32_t)(ack - fl->h_nxt) > 0) {
                fl->h_nxt = ack;
                if (fl->host_eof && !fl->slen && ack == fl->h_max && data_acked < acked) fl->fin_sent = 1;
            }
            fl->rto_ms = RTO_MS;
            fl->rto_at = fl->h_una != fl->h_nxt ? now_ns() + RTO_MS * 1000000ull : 0;
            fl->dupacks = 0;
            out_kick = 1;                           /* other flows may send now (GUEST_INFLIGHT) */
        } else if (fl->state == T_EST && ack == fl->h_una && fl->h_nxt != fl->h_una && !n && !(fl_ & 0x01) &&
                   win == fl->g_win && ++fl->dupacks == 2) {
            /* fast retransmit: the guest got a later segment but not the one at h_una (dropped: no buffer) */
            uint32_t k = fl->slen < fl->g_mss ? fl->slen : fl->g_mss;
            if (k) { tcp_send(fl, 0x18, fl->h_una, fl->sbuf, k, 0); fl->retx++; }
        }
        fl->g_win = win;
    }
    if (fl->state != T_EST) return;
    int need_ack = 0;
    if (n || (fl_ & 0x01)) {
        if (seq == fl->g_next) {
            size_t w = 0;
            if (n && !fl->guest_fin) {
                ssize_t r = send(fl->fd, data, n, MSG_NOSIGNAL | MSG_DONTWAIT);
                if (r > 0) w = (size_t)r;
                else if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                    tcp_send(fl, 0x14, fl->h_nxt, NULL, 0, 0); flow_free(fl, "host send error"); return;
                }
            }
            fl->g_next += (uint32_t)w;
            fl->bytes_out += w;
            if ((fl_ & 0x01) && w == n && !fl->guest_fin) {
                fl->g_next++; fl->guest_fin = 1;
                shutdown(fl->fd, SHUT_WR);
            }
        }
        need_ack = 1;                               /* in order or not: (dup) ACK what we have */
    }
    if (need_ack) tcp_send(fl, 0x10, fl->h_nxt, NULL, 0, 0);
    tcp_output(fl);
    if (fl->guest_fin && fl->fin_sent && fl->h_una == fl->h_nxt) flow_free(fl, "done");
}

static void udp_from_guest(uint32_t gip, uint32_t rip, const uint8_t *u, size_t len)
{
    if (len < 8) return;
    uint16_t gport = get16(u), rport = get16(u + 2), ul = get16(u + 4);
    if (ul < 8 || ul > len) return;
    flow_t *fl = flow_find(0, gip, gport, rip, rport);
    if (!fl) {
        fl = flow_new();
        fl->gip = gip; fl->rip = rip; fl->gport = gport; fl->rport = rport;
        fl->fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        uint32_t to = (rport == 53 && dns_override) ? dns_override : rip;
        struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(rport), .sin_addr.s_addr = to };
        if (fl->fd < 0 || connect(fl->fd, (struct sockaddr *)&sa, sizeof sa) < 0) { flow_free(fl, "udp socket"); return; }
        if (net_log) { char a[16]; LOGI("net", "udp %u -> %s:%u", gport, ipstr(rip, a), rport); }
    }
    fl->last = now_ns();
    send(fl->fd, u + 8, ul - 8u, MSG_DONTWAIT | MSG_NOSIGNAL);
}

static void arp_from_guest(const uint8_t *a, size_t len)
{
    if (len < 28 || get16(a) != 1 || get16(a + 2) != 0x0800 || get16(a + 6) != 1) return;
    uint32_t tip; memcpy(&tip, a + 24, 4);
    uint32_t sip; memcpy(&sip, a + 14, 4);
    if (tip == sip) return;                         /* gratuitous announcement */
    frame_t *f = malloc(sizeof *f);
    if (!f) return;
    uint8_t *e = f->d, *r = e + BNEP_HDR;
    e[0] = 0; memcpy(e + 1, a + 8, 6); memcpy(e + 7, gw_mac, 6); put16(e + 13, 0x0806);
    put16(r, 1); put16(r + 2, 0x0800); r[4] = 6; r[5] = 4; put16(r + 6, 2);
    memcpy(r + 8, gw_mac, 6); memcpy(r + 14, a + 24, 4);    /* we are whoever was asked for */
    memcpy(r + 18, a + 8, 6); memcpy(r + 24, a + 14, 4);
    f->len = BNEP_HDR + 28;
    rx_enqueue(f);
}

static void from_guest(const uint8_t *fr, size_t len)
{
    if (len < BNEP_HDR || (fr[0] & 0x7F) != 0) return;     /* BNEP general only (what bt_pan_netif sends) */
    memcpy(guest_mac, fr + 7, 6);
    uint16_t et = get16(fr + 13);
    const uint8_t *p = fr + BNEP_HDR;
    size_t n = len - BNEP_HDR;
    if (et == 0x0806) { arp_from_guest(p, n); return; }
    if (et != 0x0800 || n < 20 || (p[0] >> 4) != 4) return;
    size_t ihl = (size_t)(p[0] & 15) * 4, tot = get16(p + 2);
    if (ihl < 20 || tot > n || tot < ihl) return;
    if (get16(p + 6) & 0x3FFF) return;              /* fragments: not supported */
    uint32_t src, dst; memcpy(&src, p + 12, 4); memcpy(&dst, p + 16, 4);
    guest_ip = src;
    if (p[9] == 6) tcp_from_guest(src, dst, p + ihl, tot - ihl);
    else if (p[9] == 17) udp_from_guest(src, dst, p + ihl, tot - ihl);
}

/* ------------------------------------------------------------------ host side events */
static void udp_readable(flow_t *fl)
{
    for (;;) {
        frame_t *f = malloc(sizeof *f);
        if (!f) return;
        ssize_t r = recv(fl->fd, f->d + BNEP_HDR + 28, MTU - 28, MSG_DONTWAIT);
        if (r < 0) { free(f); return; }
        uint8_t *u = f->d + BNEP_HDR + 20;
        put16(u, fl->rport); put16(u + 2, fl->gport); put16(u + 4, (uint16_t)(8 + r));
        fl->last = now_ns();
        send_ip(f, 17, fl->rip, fl->gip, 8 + (size_t)r);
    }
}

static void tcp_event(flow_t *fl, short re)
{
    if (fl->state == T_CONNECTING) {
        if (!(re & (POLLOUT | POLLERR | POLLHUP))) return;
        int err = 0; socklen_t l = sizeof err;
        getsockopt(fl->fd, SOL_SOCKET, SO_ERROR, &err, &l);
        if (err) { tcp_rst_reply(fl->gip, fl->gport, fl->rip, fl->rport, 0, fl->g_next); flow_free(fl, strerror(err)); return; }
        fl->state = T_SYNRCVD;
        tcp_send(fl, 0x12, fl->h_iss, NULL, 0, 1);  /* SYN|ACK */
        fl->h_nxt = fl->h_iss + 1;
        if (net_log) { char a[16]; LOGI("net", "tcp %u -> %s:%u connected", fl->gport, ipstr(fl->rip, a), fl->rport); }
        return;
    }
    if (fl->state != T_EST) return;
    if (re & (POLLIN | POLLHUP | POLLERR)) {
        uint32_t room = SBUF - fl->slen;
        if (room && !fl->host_eof) {
            ssize_t r = recv(fl->fd, fl->sbuf + fl->slen, room, MSG_DONTWAIT);
            if (r > 0) fl->slen += (uint32_t)r, fl->last = now_ns();
            else if (r == 0) fl->host_eof = 1;
            else if (errno != EAGAIN && errno != EWOULDBLOCK) {
                tcp_send(fl, 0x14, fl->h_nxt, NULL, 0, 0); flow_free(fl, "host recv error"); return;
            }
        }
    }
    tcp_output(fl);
    if (fl->guest_fin && fl->fin_sent && fl->h_una == fl->h_nxt) flow_free(fl, "done");
}

static void timers(void)
{
    uint64_t t = now_ns();
    pthread_mutex_lock(&q_mu);
    int queued = rxq.n;
    pthread_mutex_unlock(&q_mu);
    if (queued && t - last_poll_ns > 3000000000ull && !poll_warned) {
        LOGW("net", "guest does not poll for frames: %d queued, last poll %.1f s ago (netfw receive timer dead?)",
             queued, (t - last_poll_ns) / 1e9);
        poll_warned = 1;
    } else if (poll_warned && t - last_poll_ns < 1000000000ull) {
        LOGI("net", "guest polls for frames again");
        poll_warned = 0;
    }
    for (int i = 0; i < NFLOW; i++) {
        flow_t *fl = &flows[i];
        if (!fl->used) continue;
        uint64_t idle = t - fl->last;
        if (!fl->tcp && idle > 60ull * 1000000000u) { flow_free(fl, "udp idle"); continue; }
        if (fl->tcp && fl->state == T_CONNECTING && idle > 30ull * 1000000000u) {
            tcp_rst_reply(fl->gip, fl->gport, fl->rip, fl->rport, 0, fl->g_next); flow_free(fl, "connect timeout"); continue;
        }
        if (fl->tcp && idle > 600ull * 1000000000u) { flow_free(fl, "tcp idle"); continue; }
        if (fl->tcp && fl->state == T_SYNRCVD && rx_held) fl->last = t;    /* held: the SYN|ACK is still queued */
        else if (fl->tcp && fl->state == T_SYNRCVD && idle > 1000000000u) {
            if (++fl->retx > 10) {                  /* the guest never took our SYN|ACK: give up, tell it */
                tcp_rst_reply(fl->gip, fl->gport, fl->rip, fl->rport, fl->h_iss + 1, fl->g_next);
                char g[200];
                gst_line(g, sizeof g);
                LOGW("net", "tcp %u: guest never acked the SYN|ACK; its last receive poll %.1f s ago, %d frames queued; %s",
                     fl->gport, (t - last_poll_ns) / 1e9, rxq.n, g);
                flow_free(fl, "guest never acked the SYN|ACK");
                continue;
            }
            tcp_send(fl, 0x12, fl->h_iss, NULL, 0, 1); fl->last = t;
        }
        if (fl->tcp && fl->state == T_EST && fl->rto_at && rx_held) {
            /* frames held for the guest's message pool: nothing was lost, a retransmit would only queue duplicates */
            if (fl->rto_at < t + (uint64_t)fl->rto_ms * 1000000u) fl->rto_at = t + (uint64_t)fl->rto_ms * 1000000u;
            continue;
        }
        if (fl->tcp && fl->state == T_EST && fl->rto_at && t >= fl->rto_at) {    /* go-back-N from h_una */
            if (fl->rto_ms > 20000) { tcp_send(fl, 0x14, fl->h_nxt, NULL, 0, 0); flow_free(fl, "retransmit limit"); continue; }
            fl->h_nxt = fl->h_una;
            fl->fin_sent = 0;
            fl->retx++;
            uint32_t w = fl->g_win;
            if (!w) fl->g_win = 1;                  /* zero-window probe */
            fl->rto_at = 0;
            tcp_output(fl);
            fl->g_win = w ? fl->g_win : 0;
            fl->rto_ms *= 2;
            fl->rto_at = t + (uint64_t)fl->rto_ms * 1000000u;
        }
    }
}

static void *net_thread(void *arg)
{
    struct pollfd pf[NFLOW + 1];
    flow_t *who[NFLOW + 1];
    for (;;) {
        int n = 0;
        pf[n].fd = wake_fd[0]; pf[n].events = POLLIN; who[n++] = NULL;
        for (int i = 0; i < NFLOW; i++) {
            flow_t *fl = &flows[i];
            if (!fl->used || fl->fd < 0) continue;
            short ev = 0;
            if (!fl->tcp) ev = POLLIN;
            else if (fl->state == T_CONNECTING) ev = POLLOUT;
            else if (fl->state == T_EST && !fl->host_eof && fl->slen < SBUF) ev = POLLIN;
            if (!ev) continue;
            pf[n].fd = fl->fd; pf[n].events = ev; who[n++] = fl;
        }
        int tmo = 100;                              /* nearest retransmit (timers() runs after every wake) */
        uint64_t tnow = now_ns();
        for (int i = 0; i < NFLOW; i++)
            if (flows[i].used && flows[i].rto_at) {
                int64_t d = (int64_t)(flows[i].rto_at - tnow) / 1000000 + 1;
                if (d < tmo) tmo = d < 0 ? 0 : (int)d;
            }
        int r = poll(pf, n, tmo);
        if (r < 0 && errno != EINTR) { LOGE("net", "poll: %s", strerror(errno)); usleep(100000); }
        if (r > 0 && (pf[0].revents & POLLIN)) { char b[64]; while (read(wake_fd[0], b, sizeof b) > 0) {} }
        for (;;) {                                  /* guest frames */
            pthread_mutex_lock(&q_mu);
            frame_t *f = fq_pop(&txq);
            pthread_mutex_unlock(&q_mu);
            if (!f) break;
            from_guest(f->d, f->len);
            free(f);
        }
        if (guest_dropped) {                        /* a segment was lost in the guest: retransmit in 50 ms */
            guest_dropped = 0;
            uint64_t soon = now_ns() + 50000000u;
            for (int i = 0; i < NFLOW; i++)
                if (flows[i].used && flows[i].tcp && flows[i].state == T_EST && flows[i].h_nxt != flows[i].h_una &&
                    (!flows[i].rto_at || flows[i].rto_at > soon)) flows[i].rto_at = soon;
        }
        if (out_kick) {
            out_kick = 0;
            static int rr;
            rr = (rr + 1) % NFLOW;
            for (int k = 0; k < NFLOW; k++) {
                flow_t *fl = &flows[(rr + k) % NFLOW];
                if (fl->used && fl->tcp && fl->state == T_EST) tcp_output(fl);
            }
        }
        for (int i = 1; r > 0 && i < n; i++) {
            flow_t *fl = who[i];
            if (!pf[i].revents || !fl->used || fl->fd != pf[i].fd) continue;
            if (fl->tcp) tcp_event(fl, pf[i].revents);
            else udp_readable(fl);
        }
        timers();
    }
    return NULL;
}

/* ------------------------------------------------------------------ HLE slots (guest thread) */
static void hn_tx(cpu_regs_t *r)
{
    uint32_t src = r->r[0], len = r->r[1];
    r->r[0] = 0;
    if (!net_started || len < BNEP_HDR || len > FRAME_MAX) return;
    frame_t *f = malloc(sizeof *f);
    if (!f) return;
    memcpy(f->d, (const void *)(uintptr_t)src, len);
    f->len = (uint16_t)len;
    pthread_mutex_lock(&q_mu);
    int full = txq.n >= RXQ_MAX;
    if (!full) { fq_push(&txq, f); st_tx++; st_txb += len; }
    pthread_mutex_unlock(&q_mu);
    if (full) { free(f); st_drop++; return; }
    char c = 1;
    if (write(wake_fd[1], &c, 1) < 0) {}
    r->r[0] = 1;
}

/* guest thread, per frame: 1 = hold frames back now (GBS message pool too full, see the head of the file) */
static int rx_hold_check(uint64_t now)
{
    if (!gbs_hold_hi) return 0;
    unsigned pool = gbs_pool_in_use();
    if (rx_held) {
        if (pool > st_hold_peak) st_hold_peak = pool;
        if (pool > gbs_hold_lo) { st_held_polls++; return 1; }
        uint64_t d = now - rx_held_since;
        st_hold_ns += d;
        rx_held = 0;
        if (st_holds <= 10 || st_holds % 100 == 0)
            LOGI("net", "GBS message pool down to %u blocks: frames to the guest resume after %.0f ms", pool, d / 1e6);
        return 0;
    }
    if (pool < gbs_hold_hi) return 0;
    rx_held = 1; rx_held_since = now; st_holds++; st_held_polls++;
    if (pool > st_hold_peak) st_hold_peak = pool;
    if (st_holds <= 10 || st_holds % 100 == 0) {
        pthread_mutex_lock(&q_mu);
        int q = rxq.n;
        pthread_mutex_unlock(&q_mu);
        LOGW("net", "GBS message pool at %u blocks (app behind on socket events): holding frames to the guest until "
             "<= %u (%d queued; hold #%llu)", pool, gbs_hold_lo, q, (unsigned long long)st_holds);
    }
    return 1;
}

static void hn_rx(cpu_regs_t *r)
{
    uint32_t dst = r->r[0], max = r->r[1];
    r->r[0] = 0;
    uint64_t now = host_now_ns();
    last_poll_ns = now;
    if (!net_started) return;
    if (rx_hold_check(now)) return;
    pthread_mutex_lock(&q_mu);
    frame_t *f = rxq.head && rxq.head->len <= max ? fq_pop(&rxq) : NULL;
    if (!f && rxq.head) { f = fq_pop(&rxq); free(f); f = NULL; st_drop++; }
    pthread_mutex_unlock(&q_mu);
    if (!f) return;
    memcpy((void *)(uintptr_t)dst, f->d, f->len);
    r->r[0] = f->len;
    free(f);
}

static void hn_ctl(cpu_regs_t *r)
{
    uint32_t op = r->r[0], arg = r->r[1];
    r->r[0] = 0;
    if (op == 1) {                                  /* netfw debug build (make log): PLOG line */
        char b[200];
        const char *s = (const char *)(uintptr_t)arg;
        size_t n = 0;
        if (s) while (n < sizeof b - 1 && s[n]) { b[n] = s[n]; n++; }
        b[n] = 0;
        LOGI("netfw", "%s", b);
        return;
    }
    if (op == 4) {                                  /* netfw status (every 5 s) */
        const uint32_t *p = (const uint32_t *)(uintptr_t)arg;
        if (p) { memcpy(gst, p, sizeof gst); gst_ns = host_now_ns(); }
        return;
    }
    if (op == 3) {                                  /* netfw: its receive poll timer was dead and was restarted */
        LOGW("net", "netfw restarted its stopped receive poll (after %u polls)", arg);
        return;
    }
    if (op == 2) {                                  /* netfw: ENIP had no receive buffer, frame dropped */
        st_gdrop++;
        guest_dropped = 1;
        char c = 2;
        if (wake_fd[1] >= 0 && write(wake_fd[1], &c, 1) < 0) {}
        if (st_gdrop <= 10 || st_gdrop % 100 == 0)
            LOGW("net", "guest dropped a %u B frame: no ENIP receive buffer (%llu so far)", arg, (unsigned long long)st_gdrop);
        return;
    }
    if (op != 0) return;
    if (!net_on) { fsimport_hook(r); return; }
    if (!net_started) {
        if (pipe2(wake_fd, O_NONBLOCK | O_CLOEXEC) < 0) { LOGE("net", "pipe: %s", strerror(errno)); return; }
        for (int i = 0; i < NFLOW; i++) flows[i].fd = -1;
        if (ipc_spawn("net", net_thread, NULL)) { LOGE("net", "cannot start thread"); return; }
        last_poll_ns = host_now_ns();
        net_started = 1;
        LOGI("net", "host network up: guest 192.168.7.2 via NAT (EL71_NET=0 disables)");
    }
    r->r[0] = 1;
    fsimport_hook(r);                               /* --import: runs the FS copy in this task first */
}

/* blocks of the firmware's GBS message pool: hold frames to the guest at >= hi until <= lo; hi 0 = never (tests too) */
void hostnet_set_gbs_hold(unsigned hi, unsigned lo)
{
    gbs_hold_hi = hi;
    gbs_hold_lo = lo < hi ? lo : hi * 3 / 5;
    rx_held = 0;
}

static int hostnet_init(void)
{
    const char *e = getenv("EL71_NET");
    net_on = !(e && *e == '0');
    net_log = !(getenv("EL71_NET_LOG") && *getenv("EL71_NET_LOG") == '0');   /* one line per flow */
    const char *d = getenv("EL71_NET_DNS");
    if (d && inet_pton(AF_INET, d, &dns_override) != 1) dns_override = 0;
    const char *gh = getenv("EL71_NET_GBS_HOLD");
    if (gh) {
        unsigned hi = 0, lo = 0;
        int k = sscanf(gh, "%u:%u", &hi, &lo);
        if (k < 1) hi = GBS_HOLD_HI;
        if (k < 2 || lo >= hi) lo = hi * 3 / 5;
        hostnet_set_gbs_hold(hi, lo);
    }
    const char *rd = getenv("EL71_NET_REDIR");
    if (rd) {
        char ip[32]; unsigned p1, p2;
        if (sscanf(rd, "%u=%31[0-9.]:%u", &p1, ip, &p2) == 3 && inet_pton(AF_INET, ip, &redir_to_ip) == 1) {
            redir_port = (uint16_t)p1; redir_to_port = (uint16_t)p2;
            LOGI("net", "test redirect: tcp port %u -> %s:%u", p1, ip, p2);
        }
    }
    hle_bind_fn(HN_SLOT_TX, (void *)hn_tx, HLE_NOCOUNT, "hostnet_tx");
    hle_bind_fn(HN_SLOT_RX, (void *)hn_rx, HLE_NOCOUNT, "hostnet_rx");
    hle_bind_fn(HN_SLOT_CTL, (void *)hn_ctl, 0, "hostnet_ctl");
    return 0;
}

static void hostnet_fini(void)
{
    if (net_started)
        LOGI("net", "frames to host %llu (%llu B), to guest %llu (%llu B), dropped %llu, dropped by the guest %llu",
             (unsigned long long)st_tx, (unsigned long long)st_txb, (unsigned long long)st_rx,
             (unsigned long long)st_rxb, (unsigned long long)st_drop, (unsigned long long)st_gdrop);
    if (net_started) { char g[200]; gst_line(g, sizeof g); LOGI("net", "%s", g); }
    if (st_holds)
        LOGI("net", "GBS pool back-pressure: %llu holds, %.1f s held in all, %llu polls answered empty, pool peak %u blocks",
             (unsigned long long)st_holds, (st_hold_ns + (rx_held ? host_now_ns() - rx_held_since : 0)) / 1e9,
             (unsigned long long)st_held_polls, st_hold_peak);
}

EL71_DEVICE(hostnet, .init = hostnet_init, .fini = hostnet_fini, .prio = 150);
