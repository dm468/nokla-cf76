/* dev/gps.c — runner services 0x800: GPS for EL71 ELFs from the Nokia's own GNSS engine (rsvc_proto.h).
 *
 * Path: QMI LOC (service 0x10) of the Qualcomm modem over the MSM IPC router (AF_MSM_IPC, the transport of
 * gsm/modem.c), our own socket = one more LOC client next to KaiOS's GPS HAL (android.hardware.gnss@2.0-service-qti
 * / loc_launcher keep running untouched in EL71 mode).  Each LOC client has its own fix session in the engine, so
 * nothing of KaiOS's location state changes.  Probed 2026-12-11: node 0 port 53 instance 2; REG_EVENTS / START answer
 * at once, position reports 1 Hz (in progress: coarse cell estimate; success: a GNSS fix), SV info ~1 Hz.
 * Not chosen: the GNSS HAL (HIDL binder from a static binary, and it is KaiOS's), NMEA device nodes (none on this
 * phone; the modem's NMEA goes through LOC anyway).
 *
 * Cost when unused: nothing (no socket, no thread before the first RSVC_GPS_OPEN).  With a session: thread "gps"
 * sleeps in poll() on the socket (1 wake-up per engine report, ~2/s, plus a 1-s housekeeping tick while open).
 * Power (dev/pm.c): an open session does NOT keep EL71 busy.  pm.c calls gps_pm_idle(true) right before it releases
 * the session wakelock (EL71 idle: screen dark, keypad locked, flip closed...): the engine is stopped at once (LOC STOP
 * from that thread, before the system may suspend), the state says PAUSED; gps_pm_idle(false) when EL71 is busy again
 * (key, flip, call...) starts it again.  EL71_SUSPEND=0: pm never calls it, the engine runs as long as a session is open.
 * Sessions: up to RSVC_GPS_MAX_SESSIONS handles; one that has not called GET/SATS for GPS_KEEPALIVE_S is closed (the
 * ELF died); EL71 exit closes all (fini).  If the runner itself is killed, the kernel closes the socket and the modem's
 * QMI framework drops the client with its session.
 * Env: EL71_RSVC_GPS=0 switches the service off (rsvc.c), EL71_GPS_INTERVAL_MS (1000) fix interval. */
#define _GNU_SOURCE
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "dev.h"
#include "log.h"
#include "timers.h"
#include "rsvc.h"
#include "gps.h"

_Static_assert(sizeof(rsvc_gps_t) == 92, "rsvc_gps_t layout");
_Static_assert(sizeof(rsvc_gps_sat_t) == 12, "rsvc_gps_sat_t layout");

/* ---- MSM IPC router (as gsm/modem.c) ---- */
#define AF_MSM_IPC 27
#define MSM_IPC_ADDR_ID 2
struct msm_ipc_port_addr { uint32_t node_id, port_id; };
struct msm_ipc_port_name { uint32_t service, instance; };
struct msm_ipc_addr { unsigned char addrtype; union { struct msm_ipc_port_addr port_addr; struct msm_ipc_port_name port_name; } addr; };
struct sockaddr_msm_ipc { unsigned short family; struct msm_ipc_addr address; unsigned char reserved; };
struct msm_ipc_server_info { uint32_t node_id, port_id, service, instance; };
struct server_lookup_args {
    struct msm_ipc_port_name port_name;
    int num_entries_in_array, num_entries_found;
    uint32_t lookup_mask;
    struct msm_ipc_server_info srv_info[0];
};
#define IPC_ROUTER_IOCTL_LOOKUP_SERVER _IOWR(0xC3, 2, struct server_lookup_args)

#define GPS_KEEPALIVE_S   15
#define GPS_FIX_FRESH_MS  3000
#define GPS_RETRY_S       10
#define GPS_START_TMO_S   5
#define GPS_SILENT_S      20            /* running but no report for this long: modem restarted? start again */
#define SESSION_ID        1

static struct {
    pthread_mutex_t mu;
    bool test;                          /* unit tests: no socket, no thread; sends are recorded */
    int fd, efd;
    struct sockaddr_msm_ipc addr;
    bool thread_up;
    uint16_t txn, start_txn, reg_txn;
    bool h_open[RSVC_GPS_MAX_SESSIONS];
    uint64_t h_last[RSVC_GPS_MAX_SESSIONS];
    int nopen;
    bool paused;                        /* pm: EL71 idle */
    int eng;                            /* 0 stopped, 1 start sent, 2 running */
    bool error;
    uint64_t retry_ns, start_ns, last_ind_ns, last_fix_ns;
    uint32_t interval_ms;
    rsvc_gps_t fix;                     /* last fix fields (+ counters); state / age filled at GET */
    rsvc_gps_sat_t sats[RSVC_GPS_MAX_SATS];
    int nsats;
    uint16_t used[80];
    int nused;
    /* stats */
    uint64_t starts, pauses, pos_inds, sv_inds, fixes_all, sessions;
    uint16_t test_sent[32];
    int ntest_sent;
} G = { .mu = PTHREAD_MUTEX_INITIALIZER, .fd = -1, .efd = -1 };

bool pm_idle(void);

/* ------------------------------------------------------------------ QMI LOC parsing (pure) */
static const uint8_t *tlv(const uint8_t *p, size_t n, uint8_t type, unsigned *len)
{
    size_t i = 0;
    while (i + 3 <= n) {
        unsigned l = p[i + 1] | p[i + 2] << 8;
        if (i + 3 + l > n) return NULL;
        if (p[i] == type) { if (len) *len = l; return p + i + 3; }
        i += 3 + l;
    }
    return NULL;
}
static uint32_t le32(const uint8_t *v) { return v[0] | v[1] << 8 | v[2] << 16 | (uint32_t)v[3] << 24; }
static bool tlv_f(const uint8_t *p, size_t n, uint8_t t, float *out)
{
    unsigned l;
    const uint8_t *v = tlv(p, n, t, &l);
    if (!v || l < 4) return false;
    uint32_t u = le32(v);
    memcpy(out, &u, 4);
    return *out == *out;                /* not NaN */
}
static bool tlv_d(const uint8_t *p, size_t n, uint8_t t, double *out)
{
    unsigned l;
    const uint8_t *v = tlv(p, n, t, &l);
    if (!v || l < 8) return false;
    uint64_t u = le32(v) | (uint64_t)le32(v + 4) << 32;
    memcpy(out, &u, 8);
    return *out == *out;
}
static int32_t rnd(double v) { return (int32_t)(v < 0 ? v - 0.5 : v + 0.5); }
static uint32_t urnd(double v) { return v <= 0 ? 0 : v >= 4e9 ? 4000000000u : (uint32_t)(v + 0.5); }

/* QMI_LOC_EVENT_POSITION_REPORT_IND (0x24): 01 session status u32 (0 success, 1 in progress, 2+ failure), 02 session
 * id, 10 lat double, 11 lon double, 12 horizontal unc. circular float m, 13/14 ellipse minor/major, 18 speed m/s,
 * 1A alt ellipsoid, 1B alt MSL, 1C vertical unc., 20 heading deg, 23 technology mask, 24 DOP {p, h, v}, 25 UTC ms u64,
 * 2C SVs used {u8 n, u16 id[n]}.  Only success reports with lat/lon become fixes (returns 1); 0 otherwise. */
int gps_parse_position(const uint8_t *p, size_t n, rsvc_gps_t *f, uint16_t *used, int *nused)
{
    unsigned l;
    const uint8_t *v = tlv(p, n, 0x01, &l);
    if (!v || l < 4 || le32(v) != 0) return 0;
    double lat, lon;
    if (!tlv_d(p, n, 0x10, &lat) || !tlv_d(p, n, 0x11, &lon) || lat < -90 || lat > 90 || lon < -180 || lon > 180) return 0;
    uint32_t valid = RSVC_GPSV_POS;
    f->lat_e7 = rnd(lat * 1e7);
    f->lon_e7 = rnd(lon * 1e7);
    float x, y;
    if (tlv_f(p, n, 0x1B, &x)) { f->alt_cm = rnd(x * 100.0); valid |= RSVC_GPSV_ALT; }
    if (tlv_f(p, n, 0x1A, &x)) { f->alt_ell_cm = rnd(x * 100.0); valid |= RSVC_GPSV_ALTELL; }
    if (tlv_f(p, n, 0x18, &x)) { f->speed_cms = urnd(x * 100.0); valid |= RSVC_GPSV_SPEED; }
    if (tlv_f(p, n, 0x20, &x)) {
        double c = x;
        while (c < 0) c += 360;
        while (c >= 360) c -= 360;
        f->course_cdeg = urnd(c * 100.0) % 36000u;
        valid |= RSVC_GPSV_COURSE;
    }
    if (tlv_f(p, n, 0x12, &x)) { f->hacc_cm = urnd(x * 100.0); valid |= RSVC_GPSV_HACC; }
    else if (tlv_f(p, n, 0x14, &x)) {
        if (tlv_f(p, n, 0x13, &y) && y > x) x = y;
        f->hacc_cm = urnd(x * 100.0);
        valid |= RSVC_GPSV_HACC;
    }
    if (tlv_f(p, n, 0x1C, &x)) { f->vacc_cm = urnd(x * 100.0); valid |= RSVC_GPSV_VACC; }
    if ((v = tlv(p, n, 0x24, &l)) && l >= 12) {
        float d[2];
        uint32_t u0 = le32(v), u1 = le32(v + 4);
        memcpy(&d[0], &u0, 4);
        memcpy(&d[1], &u1, 4);
        if (d[0] > 0 || d[1] > 0) {
            f->pdop_x100 = (uint16_t)(d[0] > 600 ? 60000 : urnd(d[0] * 100.0));
            f->hdop_x100 = (uint16_t)(d[1] > 600 ? 60000 : urnd(d[1] * 100.0));
            valid |= RSVC_GPSV_DOP;
        }
    }
    if ((v = tlv(p, n, 0x25, &l)) && l >= 8) {
        uint64_t ms = le32(v) | (uint64_t)le32(v + 4) << 32;
        if (ms) {
            f->utc_ms_lo = (uint32_t)ms;
            f->utc_ms_hi = (uint32_t)(ms >> 32);
            valid |= RSVC_GPSV_TIME;
        }
    }
    f->tech = 0;
    if ((v = tlv(p, n, 0x23, &l)) && l >= 4) f->tech = (uint8_t)(le32(v) & 0x0F);
    *nused = 0;
    if ((v = tlv(p, n, 0x2C, &l)) && l >= 1) {
        unsigned k = v[0];
        if (1 + 2 * k > l) k = (l - 1) / 2;
        if (k > 80) k = 80;
        for (unsigned i = 0; i < k; i++) used[i] = (uint16_t)(v[1 + 2 * i] | v[2 + 2 * i] << 8);
        *nused = (int)k;
    }
    f->sats_used = (uint8_t)*nused;
    f->valid = valid;
    return 1;
}

/* QMI_LOC_EVENT_GNSS_SV_INFO_IND (0x25): 10 {u8 n, n x 28 bytes: u32 valid mask, u32 system, u16 svid, u8 health,
 * u32 status (0 idle, 1 search, 2 track), u8 info mask (1 ephemeris, 2 almanac), float elevation, float azimuth,
 * float SNR}.  Valid mask: 0x20 elevation, 0x40 azimuth, 0x80 SNR.  Returns the entries written (<= max), -1 no list. */
int gps_parse_sv_info(const uint8_t *p, size_t n, rsvc_gps_sat_t *out, int max)
{
    unsigned l;
    const uint8_t *v = tlv(p, n, 0x10, &l);
    if (!v || l < 1) return -1;
    unsigned k = v[0];
    if (1 + 28 * k > l) k = (l - 1) / 28;
    int m = 0;
    for (unsigned i = 0; i < k && m < max; i++) {
        const uint8_t *e = v + 1 + 28 * i;
        uint32_t vm = le32(e), sys = le32(e + 4), st = le32(e + 11);
        float el, az, snr;
        uint32_t u;
        u = le32(e + 16); memcpy(&el, &u, 4);
        u = le32(e + 20); memcpy(&az, &u, 4);
        u = le32(e + 24); memcpy(&snr, &u, 4);
        rsvc_gps_sat_t s;
        memset(&s, 0, sizeof s);
        s.svid = (uint16_t)(e[8] | e[9] << 8);
        s.system = (uint8_t)(sys <= 7 ? sys : 0);
        s.flags = (uint8_t)((st == 2 ? RSVC_SAT_TRACKED : 0) | (vm & 0x10 ? ((e[15] & 1) ? RSVC_SAT_EPH : 0) |
                                                                            ((e[15] & 2) ? RSVC_SAT_ALM : 0) : 0));
        s.snr_x10 = (uint16_t)((vm & 0x80) && snr == snr && snr > 0 ? urnd(snr * 10.0 > 9999 ? 9999 : snr * 10.0) : 0);
        s.elev = (int8_t)((vm & 0x20) && el == el && el >= -90 && el <= 90 ? rnd(el) : -128);
        s.azim = (uint16_t)((vm & 0x40) && az == az && az >= 0 && az < 360.5 ? urnd(az) % 360 : 0xFFFF);
        out[m++] = s;
    }
    return m;
}

/* ------------------------------------------------------------------ transport (G.mu held) */
static int tr_open(void)
{
    if (G.test) return 0;
    if (G.fd >= 0) return 0;
    int fd = socket(AF_MSM_IPC, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) return -RSVC_ENODEV;
    union { struct server_lookup_args a; uint8_t raw[sizeof(struct server_lookup_args) + 4 * sizeof(struct msm_ipc_server_info)]; } u;
    memset(&u, 0, sizeof u);
    u.a.port_name.service = 0x10;
    u.a.num_entries_in_array = 4;
    if (ioctl(fd, IPC_ROUTER_IOCTL_LOOKUP_SERVER, &u.a) < 0 || u.a.num_entries_found < 1) {
        close(fd);
        return -RSVC_ENODEV;
    }
    memset(&G.addr, 0, sizeof G.addr);
    G.addr.family = AF_MSM_IPC;
    G.addr.address.addrtype = MSM_IPC_ADDR_ID;
    G.addr.address.addr.port_addr.node_id = u.a.srv_info[0].node_id;
    G.addr.address.addr.port_addr.port_id = u.a.srv_info[0].port_id;
    G.fd = fd;
    LOGI("gps", "QMI LOC service: node %u port %u (instance %#x)", u.a.srv_info[0].node_id, u.a.srv_info[0].port_id,
         u.a.srv_info[0].instance);
    return 0;
}

static void tr_close(void)
{
    if (G.fd >= 0) close(G.fd);
    G.fd = -1;
}

static unsigned put_tlv(uint8_t *p, uint8_t type, const void *v, unsigned len)
{
    p[0] = type; p[1] = (uint8_t)len; p[2] = (uint8_t)(len >> 8);
    memcpy(p + 3, v, len);
    return 3 + len;
}

static int tr_send(uint16_t msg, const uint8_t *t, unsigned len)
{
    uint16_t x = ++G.txn ? G.txn : ++G.txn;
    if (G.test) {
        if (G.ntest_sent < 32) G.test_sent[G.ntest_sent++] = msg;
        return x;
    }
    if (G.fd < 0) return -1;
    uint8_t b[128];
    b[0] = 0; b[1] = (uint8_t)x; b[2] = (uint8_t)(x >> 8); b[3] = (uint8_t)msg; b[4] = (uint8_t)(msg >> 8);
    b[5] = (uint8_t)len; b[6] = (uint8_t)(len >> 8);
    memcpy(b + 7, t, len);
    if (sendto(G.fd, b, 7 + len, 0, (struct sockaddr *)&G.addr, sizeof G.addr) < 0) {
        LOGW("gps", "LOC msg %#x: %s", msg, strerror(errno));
        return -1;
    }
    return x;
}

/* ------------------------------------------------------------------ engine (G.mu held) */
static void engine_stop(const char *why)
{
    if (!G.eng) return;
    uint8_t t[8], sid = SESSION_ID;
    tr_send(0x23, t, put_tlv(t, 0x01, &sid, 1));
    G.eng = 0;
    G.fix.run_ms = 0;
    G.nsats = 0;                        /* nothing is heard while the engine is off (the last fix stays) */
    LOGI("gps", "engine stopped (%s)%s", why, G.fix.ttff_ms ? "" : ", no fix in this run");
}

static void engine_start(uint64_t now)
{
    int rc = tr_open();
    if (rc < 0) {
        if (!G.error) LOGW("gps", "no QMI LOC service (GNSS unavailable)");
        G.error = true;
        G.retry_ns = now + GPS_RETRY_S * 1000000000ull;
        return;
    }
    uint8_t t[64];
    uint64_t mask = 0x1 | 0x2 | 0x80 | 0x100;      /* position report, SV info, engine state, fix session state */
    G.reg_txn = (uint16_t)tr_send(0x21, t, put_tlv(t, 0x01, &mask, 8));
    uint8_t sid = SESSION_ID;
    uint32_t rec = 1, acc = 3, inter = 1, iv = G.interval_ms;   /* periodic, high accuracy, intermediate reports */
    unsigned k = put_tlv(t, 0x01, &sid, 1);
    k += put_tlv(t + k, 0x10, &rec, 4);
    k += put_tlv(t + k, 0x11, &acc, 4);
    k += put_tlv(t + k, 0x12, &inter, 4);
    k += put_tlv(t + k, 0x13, &iv, 4);
    int x = tr_send(0x22, t, k);
    if (x < 0) {
        G.error = true;
        G.retry_ns = now + GPS_RETRY_S * 1000000000ull;
        tr_close();                    /* look the service up again next time (modem restart) */
        return;
    }
    G.start_txn = (uint16_t)x;
    G.eng = 1;
    G.start_ns = G.last_ind_ns = now;
    G.fix.ttff_ms = 0;
    G.starts++;
    LOGI("gps", "engine start requested (session open: %d, interval %u ms)", G.nopen, G.interval_ms);
}

static void engine_sync(uint64_t now)
{
    bool want = G.nopen > 0 && !G.paused;
    if (!want) {
        engine_stop(G.nopen ? "EL71 idle: paused" : "no session");
        return;
    }
    if (G.eng == 0 && now >= G.retry_ns) engine_start(now);
    else if (G.eng == 1 && now - G.start_ns > GPS_START_TMO_S * 1000000000ull) {
        LOGW("gps", "engine start: no answer in %d s", GPS_START_TMO_S);
        engine_stop("start timeout");
        tr_close();
        G.error = true;
        G.retry_ns = now + GPS_RETRY_S * 1000000000ull;
    } else if (G.eng == 2 && now - G.last_ind_ns > GPS_SILENT_S * 1000000000ull) {
        LOGW("gps", "engine silent for %d s: starting again", GPS_SILENT_S);
        engine_stop("silent");
        tr_close();
        G.retry_ns = now;
    }
}

static void on_msg(const uint8_t *b, size_t n, uint64_t now)
{
    if (n < 7) return;
    unsigned type = b[0], txn = b[1] | b[2] << 8, msg = b[3] | b[4] << 8, len = b[5] | b[6] << 8;
    if (len > n - 7) return;
    const uint8_t *p = b + 7;
    if (type == 2) {                    /* response */
        unsigned l;
        const uint8_t *r = tlv(p, len, 0x02, &l);
        int err = r && l >= 4 && (r[0] | r[1] << 8) ? (r[2] | r[3] << 8) : 0;
        if (txn == G.start_txn && msg == 0x22 && G.eng == 1) {
            if (err) {
                LOGW("gps", "engine start refused: QMI error %d", err);
                G.eng = 0;
                G.error = true;
                G.retry_ns = now + GPS_RETRY_S * 1000000000ull;
            } else {
                G.eng = 2;
                G.error = false;
            }
        } else if (txn == G.reg_txn && msg == 0x21 && err) LOGW("gps", "REG_EVENTS: QMI error %d", err);
        return;
    }
    if (type != 4 || !G.eng) return;    /* indications after STOP: ignored */
    G.last_ind_ns = now;
    if (G.eng == 1) G.eng = 2;          /* reports flowing: started (the response may come later) */
    if (msg == 0x24) {
        G.pos_inds++;
        rsvc_gps_t f = G.fix;
        uint16_t used[80];
        int nu = 0;
        if (gps_parse_position(p, len, &f, used, &nu)) {
            bool first = !G.fix.ttff_ms;
            G.fix = f;
            memcpy(G.used, used, sizeof used[0] * (size_t)nu);
            G.nused = nu;
            G.last_fix_ns = now;
            G.fix.fixes++;
            G.fixes_all++;
            if (first) {
                G.fix.ttff_ms = (uint32_t)((now - G.start_ns) / 1000000u);
                if (!G.fix.ttff_ms) G.fix.ttff_ms = 1;
                LOGI("gps", "first fix after %.1f s: %u satellites, accuracy %.0f m", G.fix.ttff_ms / 1e3, nu,
                     G.fix.valid & RSVC_GPSV_HACC ? G.fix.hacc_cm / 100.0 : -1.0);
            }
        }
    } else if (msg == 0x25) {
        G.sv_inds++;
        rsvc_gps_sat_t s[RSVC_GPS_MAX_SATS];
        int k = gps_parse_sv_info(p, len, s, RSVC_GPS_MAX_SATS);
        if (k >= 0) {
            memcpy(G.sats, s, sizeof s[0] * (size_t)k);
            G.nsats = k;
        }
    } else if (msg == 0x2B || msg == 0x2C) {
        unsigned l;
        const uint8_t *v = tlv(p, len, 0x01, &l);
        LOGD("gps", "%s state %u", msg == 0x2B ? "engine" : "fix session", v && l >= 4 ? le32(v) : 0);
    }
}

/* ------------------------------------------------------------------ thread "gps" */
static void wake_thread(void)
{
    if (G.efd >= 0) { uint64_t one = 1; if (write(G.efd, &one, 8) < 0) {} }
}

static void housekeeping(uint64_t now)
{
    for (int i = 0; i < RSVC_GPS_MAX_SESSIONS; i++)
        if (G.h_open[i] && now - G.h_last[i] > GPS_KEEPALIVE_S * 1000000000ull) {
            G.h_open[i] = false;
            G.nopen--;
            LOGW("gps", "session %d: no GET for %d s (ELF gone?): closed", i + 1, GPS_KEEPALIVE_S);
        }
    engine_sync(now);
}

static void *gps_thread(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&G.mu);
    while (G.nopen > 0) {
        int fd = G.fd, efd = G.efd;
        pthread_mutex_unlock(&G.mu);
        struct pollfd pf[2] = { { efd, POLLIN, 0 }, { fd, POLLIN, 0 } };
        int r = poll(pf, fd >= 0 ? 2 : 1, 1000);
        uint8_t b[4096];
        int got = -1;
        if (r > 0 && (pf[0].revents & POLLIN)) { uint64_t v; if (read(efd, &v, 8) < 0) {} }
        if (r > 0 && fd >= 0 && (pf[1].revents & POLLIN)) got = (int)recv(fd, b, sizeof b, MSG_DONTWAIT);
        pthread_mutex_lock(&G.mu);
        uint64_t now = host_now_ns();
        if (got > 0 && fd == G.fd) on_msg(b, (size_t)got, now);
        housekeeping(now);
    }
    engine_stop("no session");
    tr_close();
    G.thread_up = false;
    pthread_mutex_unlock(&G.mu);
    return NULL;
}

static int ensure_thread(void)
{
    if (G.test || G.thread_up) return 0;
    if (G.efd < 0) G.efd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    if (G.efd < 0) return -RSVC_ENOMEM;
    pthread_attr_t at;
    pthread_attr_init(&at);
    pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&at, 64 * 1024);
    pthread_t th;
    int rc = pthread_create(&th, &at, gps_thread, NULL);
    pthread_attr_destroy(&at);
    if (rc) return -RSVC_ENOMEM;
    pthread_setname_np(th, "gps");
    G.thread_up = true;
    return 0;
}

/* ------------------------------------------------------------------ power hook (dev/pm.c, thread F) */
void gps_pm_idle(bool idle)
{
    pthread_mutex_lock(&G.mu);
    if (G.paused != idle && G.nopen) {
        LOGI("gps", "EL71 %s: engine %s", idle ? "idle (phone may sleep)" : "busy again", idle ? "paused" : "resumed");
        if (idle) G.pauses++;
    }
    G.paused = idle;
    if (G.nopen) {
        if (!idle) G.retry_ns = 0;
        engine_sync(host_now_ns());    /* pausing: LOC STOP goes out now, before the wakelock is released */
        wake_thread();
    }
    pthread_mutex_unlock(&G.mu);
}

/* ------------------------------------------------------------------ rsvc ops (thread F) */
bool rsvc_gps_available(void)
{
    if (G.test) return true;
    static int avail = -1;
    if (avail < 0) {
        int fd = socket(AF_MSM_IPC, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        avail = 0;
        if (fd >= 0) {
            union { struct server_lookup_args a; uint8_t raw[sizeof(struct server_lookup_args) + sizeof(struct msm_ipc_server_info)]; } u;
            memset(&u, 0, sizeof u);
            u.a.port_name.service = 0x10;
            u.a.num_entries_in_array = 1;
            avail = ioctl(fd, IPC_ROUTER_IOCTL_LOOKUP_SERVER, &u.a) == 0 && u.a.num_entries_found > 0;
            close(fd);
        }
    }
    return avail > 0;
}

static int handle_ok(uint32_t h) { return h >= 1 && h <= RSVC_GPS_MAX_SESSIONS && G.h_open[h - 1]; }

static int32_t gps_get(uint32_t h, uint32_t a, uint64_t now)
{
    if (!rsvc_rd(a, 4)) return -RSVC_EFAULT;
    uint32_t size = *(volatile uint32_t *)(uintptr_t)a;
    if (size > sizeof(rsvc_gps_t)) size = sizeof(rsvc_gps_t);
    if (size < 8 || !rsvc_wr(a, size)) return -RSVC_EFAULT;
    rsvc_gps_t v = G.fix;
    v.size = sizeof v;
    bool fresh = G.eng == 2 && G.last_fix_ns && now - G.last_fix_ns < GPS_FIX_FRESH_MS * 1000000ull;
    v.state = G.paused ? RSVC_GPS_ST_PAUSED : G.error && G.eng != 2 ? RSVC_GPS_ST_ERROR : G.eng == 1 ? RSVC_GPS_ST_STARTING :
              G.eng == 2 ? (fresh ? RSVC_GPS_ST_FIX : RSVC_GPS_ST_SEARCH) : RSVC_GPS_ST_OFF;
    v.fix_age_ms = G.last_fix_ns ? (uint32_t)((now - G.last_fix_ns) / 1000000u) : 0xFFFFFFFFu;
    int view = 0;
    for (int i = 0; i < G.nsats; i++) view += G.sats[i].snr_x10 > 0;
    v.sats_view = (uint8_t)view;
    v.sats_known = (uint8_t)G.nsats;
    v.run_ms = G.eng ? (uint32_t)((now - G.start_ns) / 1000000u) : 0;
    memset(v.reserved, 0, sizeof v.reserved);
    memcpy((void *)(uintptr_t)a, &v, size);
    (void)h;
    return (int32_t)v.state;
}

static int32_t gps_sats(uint32_t a, uint32_t max)
{
    if (max > RSVC_GPS_MAX_SATS) max = RSVC_GPS_MAX_SATS;
    if (!max) return 0;
    if (!rsvc_wr(a, max * (uint32_t)sizeof(rsvc_gps_sat_t))) return -RSVC_EFAULT;
    rsvc_gps_sat_t s[RSVC_GPS_MAX_SATS];
    int n = G.nsats;
    memcpy(s, G.sats, sizeof s[0] * (size_t)n);
    for (int i = 0; i < n; i++) {
        s[i].flags &= (uint8_t)~RSVC_SAT_USED;
        for (int k = 0; k < G.nused; k++) if (G.used[k] == s[i].svid) { s[i].flags |= RSVC_SAT_USED; break; }
    }
    for (int i = 1; i < n; i++) {     /* strongest first (insertion sort, stable) */
        rsvc_gps_sat_t x = s[i];
        int j = i - 1;
        while (j >= 0 && s[j].snr_x10 < x.snr_x10) { s[j + 1] = s[j]; j--; }
        s[j + 1] = x;
    }
    if ((uint32_t)n > max) n = (int)max;
    memcpy((void *)(uintptr_t)a, s, sizeof s[0] * (size_t)n);
    return n;
}

int32_t rsvc_gps_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    uint64_t now = host_now_ns();
    int32_t ret;
    pthread_mutex_lock(&G.mu);
    switch (op) {
    case RSVC_GPS_OPEN: {
        if (!rsvc_gps_available()) { ret = -RSVC_ENODEV; break; }
        int i = 0;
        while (i < RSVC_GPS_MAX_SESSIONS && G.h_open[i]) i++;
        if (i == RSVC_GPS_MAX_SESSIONS) { ret = -RSVC_EMFILE; break; }
        if (!G.interval_ms) {
            const char *e = getenv("EL71_GPS_INTERVAL_MS");
            G.interval_ms = e && atoi(e) >= 100 ? (uint32_t)atoi(e) : 1000;
        }
        if (!G.nopen) {                 /* a new run: forget the previous session's data */
            memset(&G.fix, 0, sizeof G.fix);
            G.nsats = G.nused = 0;
            G.last_fix_ns = 0;
            G.error = false;
            G.retry_ns = 0;
            G.paused = G.test ? false : pm_idle();
        }
        if ((ret = ensure_thread()) < 0) break;
        G.h_open[i] = true;
        G.h_last[i] = now;
        G.nopen++;
        G.sessions++;
        LOGI("gps", "session %d opened (%d open)%s", i + 1, G.nopen, G.paused ? ", EL71 idle: engine paused" : "");
        engine_sync(now);
        wake_thread();
        ret = i + 1;
        break;
    }
    case RSVC_GPS_CLOSE:
        if (!handle_ok(a1)) { ret = -RSVC_EBADF; break; }
        G.h_open[a1 - 1] = false;
        G.nopen--;
        LOGI("gps", "session %u closed (%d open)", a1, G.nopen);
        engine_sync(now);              /* the last one: LOC STOP now; the thread then closes the socket and ends */
        wake_thread();
        ret = 0;
        break;
    case RSVC_GPS_GET:
        if (!handle_ok(a1)) { ret = -RSVC_EBADF; break; }
        G.h_last[a1 - 1] = now;
        ret = gps_get(a1, a2, now);
        break;
    case RSVC_GPS_SATS:
        if (!handle_ok(a1)) { ret = -RSVC_EBADF; break; }
        G.h_last[a1 - 1] = now;
        ret = gps_sats(a2, a3);
        break;
    default:
        ret = -RSVC_ENOSYS;
    }
    pthread_mutex_unlock(&G.mu);
    return ret;
}

/* EL71 exit: stop the engine, let the thread end */
void rsvc_gps_fini(void)
{
    pthread_mutex_lock(&G.mu);
    if (G.sessions)
        LOGI("gps", "%llu sessions, %llu engine starts, %llu pauses, %llu position / %llu satellite reports, %llu fixes",
             (unsigned long long)G.sessions, (unsigned long long)G.starts, (unsigned long long)G.pauses,
             (unsigned long long)G.pos_inds, (unsigned long long)G.sv_inds, (unsigned long long)G.fixes_all);
    memset(G.h_open, 0, sizeof G.h_open);
    G.nopen = 0;
    engine_stop("EL71 exit");
    wake_thread();
    pthread_mutex_unlock(&G.mu);
    for (int i = 0; i < 100; i++) {     /* <= 1 s for the thread to close the socket */
        pthread_mutex_lock(&G.mu);
        bool up = G.thread_up;
        pthread_mutex_unlock(&G.mu);
        if (!up) break;
        usleep(10000);
    }
    pthread_mutex_lock(&G.mu);
    if (!G.thread_up) tr_close();
    pthread_mutex_unlock(&G.mu);
}

/* ------------------------------------------------------------------ unit tests */
void gps_test_mode(bool on)
{
    pthread_mutex_lock(&G.mu);
    G.test = on;
    memset(G.h_open, 0, sizeof G.h_open);
    G.nopen = 0;
    G.eng = 0;
    G.paused = false;
    G.ntest_sent = 0;
    pthread_mutex_unlock(&G.mu);
}
void gps_test_feed(const uint8_t *msg, size_t n, uint64_t now)
{
    pthread_mutex_lock(&G.mu);
    on_msg(msg, n, now);
    pthread_mutex_unlock(&G.mu);
}
void gps_test_tick(uint64_t now)
{
    pthread_mutex_lock(&G.mu);
    housekeeping(now);
    pthread_mutex_unlock(&G.mu);
}
int gps_test_sent(uint16_t *out, int max)
{
    pthread_mutex_lock(&G.mu);
    int n = G.ntest_sent < max ? G.ntest_sent : max;
    memcpy(out, G.test_sent, sizeof out[0] * (size_t)n);
    G.ntest_sent = 0;
    pthread_mutex_unlock(&G.mu);
    return n;
}
uint16_t gps_test_start_txn(void) { return G.start_txn; }
int gps_test_engine(void) { return G.eng; }
