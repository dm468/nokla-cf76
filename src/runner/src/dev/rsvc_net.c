/* dev/rsvc_net.c — runner services, client sockets on the Nokia's own network (rsvc_proto.h 0x400..0x408).
 *
 * Plain host sockets (Wi-Fi / LTE routing of KaiOS), all NON-BLOCKING and driven from thread F: an op never waits,
 * so the firmware never stalls on the network.  No bind / listen / accept exists in the API: nothing is opened to
 * the network.  Refused destinations: 0.0.0.0/8, 127.0.0.0/8 (the runner's IPC port, el71d, other local daemons;
 * EL71_RSVC_NET_LOOPBACK=1 allows it for tests), 224.0.0.0/3 (multicast, broadcast).
 * DNS: a tiny A-record client of our own over UDP (static glibc's resolver needs /etc/resolv.conf, which KaiOS does
 * not have): EL71_NET_DNS (as hostnet.c) or 8.8.8.8, then 1.1.1.1 after 1.5 s, gives up after 5 s.  The query is
 * sent at RESOLVE and the answer picked up by RESOLVE_GET (non-blocking recv).
 * Seccomp (--seccomp): the filter only traps syscalls made FROM guest code ranges (trap.c); these calls come from
 * runner code, so they need no filter change.  SIGPIPE: send() uses MSG_NOSIGNAL. */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "log.h"
#include "rsvc.h"

#define RSVC_NET_MAX 16
#define DNS_MAX 8

static struct {
    int fd[RSVC_NET_MAX];               /* host fd + 1 */
    uint8_t type[RSVC_NET_MAX];
    uint64_t socks, connects, refused, tx, rx, dns_ok, dns_fail;
    bool loopback_ok, inited;
    uint32_t dns_srv[2];
    uint16_t dns_port;
} ns;

static struct dnsq {
    bool used;
    int fd;
    uint16_t id;
    int tries;
    uint64_t t0, sent;
    uint8_t q[300];
    unsigned qlen;
    char name[256];
} dq[DNS_MAX];

unsigned rsvc_net_max(void) { return RSVC_NET_MAX; }

bool rsvc_net_available(void)
{
    const char *e = getenv("EL71_NET");
    return !(e && (!strcmp(e, "0") || !strcmp(e, "off")));
}

static void net_init(void)
{
    if (ns.inited) return;
    ns.inited = true;
    const char *e = getenv("EL71_RSVC_NET_LOOPBACK");
    ns.loopback_ok = e && !strcmp(e, "1");
    ns.dns_srv[0] = htonl(0x08080808u);
    ns.dns_srv[1] = htonl(0x01010101u);
    const char *d = getenv("EL71_NET_DNS");
    struct in_addr a;
    if (d && inet_pton(AF_INET, d, &a) == 1) ns.dns_srv[0] = ns.dns_srv[1] = a.s_addr;
    ns.dns_port = 53;
    e = getenv("EL71_RSVC_DNS");                     /* ip[:port] (tests: a fake server on loopback) */
    if (e && *e) {
        char b[64];
        snprintf(b, sizeof b, "%s", e);
        char *c = strchr(b, ':');
        if (c) { *c = 0; ns.dns_port = (uint16_t)atoi(c + 1); }
        if (inet_pton(AF_INET, b, &a) == 1) ns.dns_srv[0] = ns.dns_srv[1] = a.s_addr;
    }
}

static uint64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u;
}

static int32_t err(int e)
{
    switch (e) {
    case EAGAIN: return -RSVC_EAGAIN;
    case EINPROGRESS: return -RSVC_EINPROGRESS;
    case EALREADY: return -RSVC_EALREADY;
    case ECONNREFUSED: return -RSVC_ECONNREFUSED;
    case ECONNRESET: case EPIPE: return -RSVC_ECONNRESET;
    case ETIMEDOUT: return -RSVC_ETIMEDOUT;
    case ENETUNREACH: case EHOSTUNREACH: return -RSVC_EHOSTUNREACH;
    case ENOTCONN: case EDESTADDRREQ: return -RSVC_ENOTCONN;
    case EMFILE: case ENFILE: return -RSVC_EMFILE;
    case ENOMEM: case ENOBUFS: return -RSVC_ENOMEM;
    case EACCES: case EPERM: return -RSVC_EACCES;
    case EISCONN: return 0;
    default: return -RSVC_EIO;
    }
}

static int hfd(uint32_t s) { return s < RSVC_NET_MAX && ns.fd[s] ? ns.fd[s] - 1 : -1; }

/* refused destinations (memory-order ipv4 as in struct in_addr) */
static bool dest_ok(uint32_t ip)
{
    uint32_t h = ntohl(ip);
    if ((h >> 24) == 0) return false;
    if ((h >> 24) == 127) return ns.loopback_ok;
    if ((h >> 29) == 7) return false;                  /* 224.0.0.0/3: multicast, reserved, 255.255.255.255 */
    return true;
}

static int32_t s_socket(uint32_t type)
{
    if (type != RSVC_SOCK_TCP && type != RSVC_SOCK_UDP) return -RSVC_EINVAL;
    int slot = -1;
    for (int i = 0; i < RSVC_NET_MAX; i++) if (!ns.fd[i]) { slot = i; break; }
    if (slot < 0) return -RSVC_EMFILE;
    int f = socket(AF_INET, (type == RSVC_SOCK_TCP ? SOCK_STREAM : SOCK_DGRAM) | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (f < 0) return err(errno);
    if (type == RSVC_SOCK_TCP) {
        int one = 1;
        setsockopt(f, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    }
    ns.fd[slot] = f + 1;
    ns.type[slot] = (uint8_t)type;
    ns.socks++;
    return slot;
}

static int32_t s_connect(uint32_t s, uint32_t ip, uint32_t port)
{
    int f = hfd(s);
    if (f < 0) return -RSVC_EBADF;
    if (!port || port > 65535) return -RSVC_EINVAL;
    if (!dest_ok(ip)) {
        ns.refused++;
        if (log_once(0x52534E0000000000ull | ip)) LOGW("rsvc", "net: connect to %s refused (local / broadcast)", inet_ntoa((struct in_addr){ ip }));
        return -RSVC_EACCES;
    }
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = ip };
    ns.connects++;
    if (connect(f, (struct sockaddr *)&a, sizeof a)) return err(errno);
    return 0;
}

static int32_t s_xfer(bool tx, uint32_t s, uint32_t buf, uint32_t len)
{
    int f = hfd(s);
    if (f < 0) return -RSVC_EBADF;
    if (len > (1u << 20)) len = 1u << 20;
    if (tx ? !rsvc_rd(buf, len) : !rsvc_wr(buf, len)) return -RSVC_EFAULT;
    ssize_t n;
    do n = tx ? send(f, (const void *)(uintptr_t)buf, len, MSG_NOSIGNAL | MSG_DONTWAIT)
              : recv(f, (void *)(uintptr_t)buf, len, MSG_DONTWAIT);
    while (n < 0 && errno == EINTR);
    if (n < 0) return err(errno);
    if (tx) ns.tx += n; else ns.rx += n;
    return (int32_t)n;
}

static int32_t s_poll(uint32_t s, uint32_t want)
{
    int f = hfd(s);
    if (f < 0) return -RSVC_EBADF;
    struct pollfd p = { f, (short)((want & RSVC_POLLIN ? POLLIN : 0) | (want & RSVC_POLLOUT ? POLLOUT : 0)), 0 };
    int r = poll(&p, 1, 0);
    if (r < 0) return err(errno);
    uint32_t o = 0;
    if (p.revents & POLLIN) o |= RSVC_POLLIN;
    if (p.revents & POLLOUT) o |= RSVC_POLLOUT;
    if (p.revents & POLLERR) o |= RSVC_POLLERR;
    if (p.revents & POLLHUP) o |= RSVC_POLLHUP;
    return (int32_t)o;
}

/* ---- DNS ---- */
static void dns_free(struct dnsq *q)
{
    if (q->fd >= 0) close(q->fd);
    q->fd = -1;
    q->used = false;
}

static int dns_send(struct dnsq *q)
{
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(ns.dns_port), .sin_addr.s_addr = ns.dns_srv[q->tries & 1] };
    q->tries++;
    q->sent = now_ms();
    return sendto(q->fd, q->q, q->qlen, MSG_NOSIGNAL | MSG_DONTWAIT, (struct sockaddr *)&a, sizeof a) == (ssize_t)q->qlen ? 0 : -1;
}

static int32_t dns_start(uint32_t gname)
{
    char name[256];
    int rc = rsvc_str(gname, name, sizeof name);
    if (rc) return rc;
    size_t n = strlen(name);
    if (n && name[n - 1] == '.') name[--n] = 0;
    if (!n) return -RSVC_EINVAL;
    int slot = -1;
    for (int i = 0; i < DNS_MAX; i++) if (!dq[i].used) { slot = i; break; }
    if (slot < 0) return -RSVC_EBUSY;
    struct dnsq *q = &dq[slot];
    memset(q, 0, sizeof *q);
    q->fd = -1;
    snprintf(q->name, sizeof q->name, "%s", name);
    q->used = true;
    q->t0 = now_ms();
    struct in_addr ia;
    if (inet_pton(AF_INET, name, &ia) == 1) { q->qlen = 0; return slot; }      /* dotted quad: answered by GET */
    /* query: header + QNAME + QTYPE A + QCLASS IN */
    uint8_t *o = q->q;
    uint16_t id;
    if (getentropy(&id, sizeof id)) id = (uint16_t)(now_ms() * 2654435761u >> 16);
    q->id = id;
    o[0] = id >> 8; o[1] = id & 0xFF; o[2] = 0x01; o[3] = 0x00;        /* RD */
    o[4] = 0; o[5] = 1; memset(o + 6, 0, 6);
    unsigned k = 12;
    for (char *s = name; *s;) {
        char *dot = strchr(s, '.');
        size_t l = dot ? (size_t)(dot - s) : strlen(s);
        if (!l || l > 63 || k + l + 6 > sizeof q->q) { q->used = false; return -RSVC_EINVAL; }
        o[k++] = (uint8_t)l;
        memcpy(o + k, s, l);
        k += l;
        s += l + (dot ? 1 : 0);
        if (!dot) break;
    }
    o[k++] = 0;
    o[k++] = 0; o[k++] = 1; o[k++] = 0; o[k++] = 1;
    q->qlen = k;
    q->fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (q->fd < 0) { int e = errno; q->used = false; return err(e); }
    dns_send(q);
    return slot;
}

static int dns_skip_name(const uint8_t *m, unsigned len, unsigned *k)
{
    for (int guard = 0; guard < 128; guard++) {
        if (*k >= len) return -1;
        uint8_t l = m[*k];
        if (!l) { (*k)++; return 0; }
        if ((l & 0xC0) == 0xC0) { *k += 2; return *k <= len ? 0 : -1; }
        if (l & 0xC0) return -1;
        *k += 1 + l;
    }
    return -1;
}

/* 1 = got ip, 0 = no answer yet, < 0 = -RSVC_ENOENT */
static int dns_parse(struct dnsq *q, const uint8_t *m, unsigned len, uint32_t *ip)
{
    if (len < 12 || m[0] != (q->id >> 8) || m[1] != (q->id & 0xFF) || !(m[2] & 0x80)) return 0;
    if ((m[3] & 0x0F) == 3) return -RSVC_ENOENT;              /* NXDOMAIN */
    if ((m[3] & 0x0F) != 0) return 0;                          /* SERVFAIL etc.: wait for a retry / the other server */
    unsigned qd = m[4] << 8 | m[5], an = m[6] << 8 | m[7], k = 12;
    for (unsigned i = 0; i < qd; i++) { if (dns_skip_name(m, len, &k)) return 0; k += 4; }
    for (unsigned i = 0; i < an && k < len; i++) {
        if (dns_skip_name(m, len, &k) || k + 10 > len) return 0;
        unsigned type = m[k] << 8 | m[k + 1], cls = m[k + 2] << 8 | m[k + 3], rdl = m[k + 8] << 8 | m[k + 9];
        k += 10;
        if (k + rdl > len) return 0;
        if (type == 1 && cls == 1 && rdl == 4) { memcpy(ip, m + k, 4); return 1; }
        k += rdl;                                              /* CNAME etc.: the A record follows */
    }
    return -RSVC_ENOENT;
}

static int32_t dns_get(uint32_t h, uint32_t out)
{
    if (h >= DNS_MAX || !dq[h].used) return -RSVC_EBADF;
    if (!rsvc_wr(out, 4)) return -RSVC_EFAULT;
    struct dnsq *q = &dq[h];
    uint32_t ip = 0;
    if (!q->qlen) {                                            /* dotted quad */
        inet_pton(AF_INET, q->name, &ip);
        dns_free(q);
        memcpy((void *)(uintptr_t)out, &ip, 4);
        return 0;
    }
    uint8_t m[1500];
    for (;;) {
        ssize_t n = recv(q->fd, m, sizeof m, MSG_DONTWAIT);
        if (n < 0) break;
        int r = dns_parse(q, m, (unsigned)n, &ip);
        if (r == 1) {
            ns.dns_ok++;
            LOGI("rsvc", "net: %s = %s (%llu ms)", q->name, inet_ntoa((struct in_addr){ ip }), (unsigned long long)(now_ms() - q->t0));
            dns_free(q);
            memcpy((void *)(uintptr_t)out, &ip, 4);
            return 0;
        }
        if (r < 0) { ns.dns_fail++; LOGI("rsvc", "net: %s: no such name", q->name); dns_free(q); return r; }
    }
    uint64_t t = now_ms();
    if (t - q->t0 > 5000) { ns.dns_fail++; LOGI("rsvc", "net: %s: DNS timeout", q->name); dns_free(q); return -RSVC_ETIMEDOUT; }
    if (t - q->sent > 1500) dns_send(q);                      /* retry, alternating servers */
    return -RSVC_EAGAIN;
}

void rsvc_net_call(cpu_regs_t *r)
{
    uint32_t op = r->r[0], a1 = r->r[1], a2 = r->r[2], a3 = r->r[3];
    int32_t ret;
    if (!rsvc_net_available()) { r->r[0] = (uint32_t)-RSVC_ENOSYS; return; }
    net_init();
    switch (op) {
    case RSVC_NET_SOCKET: ret = s_socket(a1); break;
    case RSVC_NET_CONNECT: ret = s_connect(a1, a2, a3); break;
    case RSVC_NET_SEND: ret = s_xfer(true, a1, a2, a3); break;
    case RSVC_NET_RECV: ret = s_xfer(false, a1, a2, a3); break;
    case RSVC_NET_CLOSE: {
        int f = hfd(a1);
        if (f < 0) { ret = -RSVC_EBADF; break; }
        ns.fd[a1] = 0;
        close(f);
        ret = 0;
        break;
    }
    case RSVC_NET_POLL: ret = s_poll(a1, a2); break;
    case RSVC_NET_ERROR: {
        int f = hfd(a1), e = 0;
        socklen_t l = sizeof e;
        if (f < 0) { ret = -RSVC_EBADF; break; }
        ret = getsockopt(f, SOL_SOCKET, SO_ERROR, &e, &l) ? err(errno) : e ? err(e) : 0;
        break;
    }
    case RSVC_NET_RESOLVE: ret = dns_start(a1); break;
    case RSVC_NET_RESOLVE_GET: ret = dns_get(a1, a2); break;
    default: ret = -RSVC_ENOSYS;
    }
    r->r[0] = (uint32_t)ret;
}

void rsvc_net_fini(void)
{
    int open_n = 0;
    for (int i = 0; i < RSVC_NET_MAX; i++) if (ns.fd[i]) { close(ns.fd[i] - 1); ns.fd[i] = 0; open_n++; }
    for (int i = 0; i < DNS_MAX; i++) if (dq[i].used) dns_free(&dq[i]);
    if (ns.socks)
        LOGI("rsvc", "net: %llu sockets (%d left open), %llu connects, %llu refused, %llu KB sent, %llu KB received, "
             "DNS %llu ok / %llu failed", (unsigned long long)ns.socks, open_n, (unsigned long long)ns.connects,
             (unsigned long long)ns.refused, (unsigned long long)(ns.tx >> 10), (unsigned long long)(ns.rx >> 10),
             (unsigned long long)ns.dns_ok, (unsigned long long)ns.dns_fail);
}
