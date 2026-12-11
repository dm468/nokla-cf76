/* modem.c — Nokia modem bridge over QMI / MSM IPC router (modem.h).
 * One thread ("modem") owns the socket: it polls SIM/registration/operator/signal, receives indications (voice call
 * status, WMS MT messages) and the responses to requests made by other threads (modem_dial ... wait for them).
 * Message format on the IPC router: no QMUX header, just the QMI SDU: u8 flags (0 req, 2 resp, 4 ind), u16 txn,
 * u16 msg id, u16 length, TLVs (QCCI ipc_router transport). */
#define _GNU_SOURCE
#include <errno.h>
#include <grp.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "dev.h"
#include "log.h"
#include "modem.h"
#include "simcard.h"

const char *modem_opt;

/* ------------------------------------------------------------------ QMI helpers (pure) */
const uint8_t *qmi_tlv(const uint8_t *p, size_t n, uint8_t type, unsigned *len)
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

int qmi_result(const uint8_t *p, size_t n)
{
    unsigned l;
    const uint8_t *v = qmi_tlv(p, n, 0x02, &l);
    if (!v || l < 4) return -1;
    return (v[0] | v[1] << 8) ? (v[2] | v[3] << 8) : 0;
}

unsigned qmi_put_tlv(uint8_t *p, uint8_t type, const void *v, unsigned len)
{
    p[0] = type; p[1] = (uint8_t)len; p[2] = (uint8_t)(len >> 8);
    if (len) memcpy(p + 3, v, len);
    return 3 + len;
}

int modem_bars(int dbm)
{
    if (dbm == 0) return 0;
    return dbm >= -73 ? 5 : dbm >= -83 ? 4 : dbm >= -93 ? 3 : dbm >= -103 ? 2 : dbm >= -109 ? 1 : 0;
}

/* NAS GET_SIG_INFO (0x4F) response (2026-12-11, for EL71_GSM=hle bars): on LTE, GET_SIGNAL_STRENGTH (0x20) often
 * answers -125 dBm ("no measurement"); the per-RAT TLVs carry the real level: 0x12 GSM {i8 rssi}, 0x13 WCDMA
 * {i8 rssi, i16 ecio}, 0x14 LTE {i8 rssi, i8 rsrq, i16 rsrp, i16 snr}.  LTE: bars from RSRP (-85/-95/-105/-115),
 * rssi_dbm = LTE RSSI; else WCDMA/GSM RSSI with modem_bars().  Returns 1 if a level was taken. */
int qmi_parse_sig_info(const uint8_t *p, size_t n, modem_status_t *s)
{
    unsigned l;
    const uint8_t *v = qmi_tlv(p, n, 0x14, &l);
    if (v && l >= 4) {
        int rssi = (int8_t)v[0], rsrp = (int16_t)(v[2] | v[3] << 8);
        if (rsrp < -30 && rsrp > -150) {
            s->rssi_dbm = rssi < 0 ? rssi : rsrp;
            s->bars = rsrp >= -85 ? 5 : rsrp >= -95 ? 4 : rsrp >= -105 ? 3 : rsrp >= -115 ? 2 : 1;
            return 1;
        }
    }
    static const uint8_t t[2] = { 0x13, 0x12 };
    for (int i = 0; i < 2; i++) {
        v = qmi_tlv(p, n, t[i], &l);
        if (v && l >= 1 && (int8_t)v[0] < 0 && (int8_t)v[0] > -120) {
            s->rssi_dbm = (int8_t)v[0];
            s->bars = modem_bars(s->rssi_dbm);
            return 1;
        }
    }
    return 0;
}

/* data registration type (modem.h): ps_attach 1 = attached; rif = QMI radio interfaces (4 GSM, 5 UMTS, 8 LTE,
 * 9 TD-SCDMA); caps = data service capabilities (1 GPRS, 2 EDGE, 3 HSDPA, 4 HSUPA, 5 WCDMA, 9 GSM, 11 LTE,
 * 12 HSDPA+, 13 DC-HSDPA+) */
int qmi_data_type(int ps_attach, const uint8_t *rif, unsigned n_rif, const uint8_t *caps, unsigned n_caps)
{
    if (ps_attach != 1) return MODEM_DATA_NONE;
    bool lte = false, umts = false, gsm = false, c_lte = false, c_3g = false, c_edge = false, c_gprs = false;
    for (unsigned i = 0; i < n_rif; i++) {
        lte |= rif[i] == 8;
        umts |= rif[i] == 5 || rif[i] == 9;
        gsm |= rif[i] == 4;
    }
    for (unsigned i = 0; i < n_caps; i++) {
        c_lte |= caps[i] == 11;
        c_3g |= caps[i] == 3 || caps[i] == 4 || caps[i] == 5 || caps[i] == 12 || caps[i] == 13;
        c_edge |= caps[i] == 2;
        c_gprs |= caps[i] == 1;
    }
    if (lte) return MODEM_DATA_4G;
    if (umts) return MODEM_DATA_3G;
    if (gsm) return c_edge ? MODEM_DATA_E : MODEM_DATA_G;
    return c_lte ? MODEM_DATA_4G : c_3g ? MODEM_DATA_3G : c_edge ? MODEM_DATA_E : c_gprs ? MODEM_DATA_G : MODEM_DATA_NONE;
}

/* NAS GET_SERVING_SYSTEM (0x24) response: TLV 01 {reg, cs_attach, ps_attach, network, n, radio_if[n]},
 * TLV 11 data service capabilities {n, cap[n]} */
void qmi_parse_serving_system(const uint8_t *p, size_t n, modem_status_t *s)
{
    unsigned l, lc = 0;
    const uint8_t *v = qmi_tlv(p, n, 0x01, &l), *c = qmi_tlv(p, n, 0x11, &lc);
    if (c && (lc < 1 || 1u + c[0] > lc)) c = NULL;
    if (v && l >= 5) {
        /* registration_state: 0 not registered, 1 registered, 2 searching, 3 denied, 4 unknown */
        s->reg = v[0] == 1 ? MODEM_REG_HOME : v[0] == 2 ? MODEM_REG_SEARCHING : v[0] == 3 ? MODEM_REG_DENIED :
                 v[0] == 0 ? MODEM_REG_NONE : MODEM_REG_UNKNOWN;
        if (s->reg == MODEM_REG_HOME && v[1] != 1) s->reg = MODEM_REG_SEARCHING;   /* CS not attached */
        s->rat = v[4] && l >= 6 ? v[5] : 0;
        s->ps = v[2];
        unsigned nr = v[4] <= l - 5 ? v[4] : l - 5;
        s->data = qmi_data_type(v[2], v + 5, nr, c ? c + 1 : NULL, c ? c[0] : 0);
    }
    /* roaming indicator: 0 = roaming ON, 1 = OFF */
    if ((v = qmi_tlv(p, n, 0x10, &l)) && l >= 1 && v[0] == 0 && s->reg == MODEM_REG_HOME) s->reg = MODEM_REG_ROAMING;
    if ((v = qmi_tlv(p, n, 0x12, &l)) && l >= 5) {
        s->mcc = v[0] | v[1] << 8;
        s->mnc = v[2] | v[3] << 8;
    }
    if ((v = qmi_tlv(p, n, 0x1A, &l)) && l >= 5) s->mnc_len = v[4] ? 3 : 2;   /* mnc_includes_pcs_digit */
    else if (!s->mnc_len) s->mnc_len = 2;
}

static void copy_name(char *dst, size_t sz, const uint8_t *src, unsigned len, unsigned enc)
{
    size_t k = 0;
    if (enc == 1) {                  /* UCS2 LE: keep ASCII */
        for (unsigned i = 0; i + 1 < len && k + 1 < sz; i += 2) dst[k++] = src[i + 1] || src[i] >= 0x80 ? '?' : (char)src[i];
    } else {
        for (unsigned i = 0; i < len && k + 1 < sz; i++) dst[k++] = src[i] >= 0x20 && src[i] < 0x7F ? (char)src[i] : '?';
    }
    dst[k] = 0;
}

/* NAS GET_PLMN_NAME (0x44) response TLV 0x10: spn_enc, spn_len, spn, short{enc, ci, spare, len, name},
 * long{enc, ci, spare, len, name} */
void qmi_parse_plmn_name(const uint8_t *p, size_t n, modem_status_t *s)
{
    unsigned l, i = 0;
    const uint8_t *v = qmi_tlv(p, n, 0x10, &l);
    if (!v || l < 2) return;
    unsigned enc = v[i++], len = v[i++];
    if (i + len > l) return;
    copy_name(s->spn, sizeof s->spn, v + i, len, enc); i += len;
    if (i + 4 > l) return;
    enc = v[i]; len = v[i + 3]; i += 4;
    if (i + len > l) return;
    copy_name(s->short_name, sizeof s->short_name, v + i, len, enc); i += len;
    if (i + 4 > l) return;
    enc = v[i]; len = v[i + 3]; i += 4;
    if (i + len > l) return;
    copy_name(s->long_name, sizeof s->long_name, v + i, len, enc);
}

/* UIM GET_CARD_STATUS (0x2F) response TLV 0x10, primary GW application */
void qmi_parse_card_status(const uint8_t *p, size_t n, modem_status_t *s)
{
    unsigned l;
    const uint8_t *v = qmi_tlv(p, n, 0x10, &l);
    s->sim = MODEM_SIM_UNKNOWN;
    if (!v || l < 9) return;
    unsigned gw = v[0] | v[1] << 8, slots = v[8], i = 9;
    for (unsigned sl = 0; sl < slots; sl++) {
        if (i + 6 > l) return;
        unsigned card = v[i], napps = v[i + 5];
        i += 6;
        if (sl == 0) s->sim = card == 0 ? MODEM_SIM_ABSENT : card == 2 ? MODEM_SIM_ERROR : MODEM_SIM_UNKNOWN;
        for (unsigned a = 0; a < napps; a++) {
            if (i + 7 > l) return;
            unsigned state = v[i + 1], aidlen = v[i + 6];
            unsigned pin = i + 7 + aidlen;
            if (pin + 7 > l) return;            /* univ_pin, pin1 state/retries, puk1, pin2 state/retries, puk2 */
            if (sl == (gw >> 8) && a == (gw & 0xFF) && gw != 0xFFFF) {
                s->sim = state == 7 ? MODEM_SIM_READY : state == 2 ? MODEM_SIM_PIN : (state == 3 || state == 5) ? MODEM_SIM_PUK :
                         state == 6 ? MODEM_SIM_ERROR : MODEM_SIM_UNKNOWN;
                s->pin_retries = v[pin + 2];
            }
            i = pin + 7;
        }
    }
}

/* VOICE ALL_CALL_STATUS_IND (0x2E: info 0x01, numbers 0x10) / GET_ALL_CALL_INFO resp (0x2F: 0x10, 0x11).
 * info: n, {id, state, type, dir, mode, mpty, als} x n; numbers: n, {id, pi, len, digits} x n */
int qmi_parse_calls(const uint8_t *p, size_t n, uint8_t info_tlv, uint8_t num_tlv, modem_call_t *c, int max)
{
    unsigned l;
    const uint8_t *v = qmi_tlv(p, n, info_tlv, &l);
    if (!v || l < 1) return 0;
    int cnt = 0;
    for (unsigned k = 0, i = 1; k < v[0] && i + 7 <= l && cnt < max; k++, i += 7) {
        memset(&c[cnt], 0, sizeof c[cnt]);
        c[cnt].id = v[i]; c[cnt].state = v[i + 1]; c[cnt].type = v[i + 2]; c[cnt].dir = v[i + 3];
        cnt++;
    }
    if ((v = qmi_tlv(p, n, num_tlv, &l)) && l >= 1) {
        for (unsigned k = 0, i = 1; k < v[0] && i + 3 <= l; k++) {
            unsigned id = v[i], pi = v[i + 1], len = v[i + 2];
            if (i + 3 + len > l) break;
            for (int j = 0; j < cnt; j++)
                if (c[j].id == id) {
                    c[j].pi = (uint8_t)pi;
                    unsigned m = len < sizeof c[j].number - 1 ? len : sizeof c[j].number - 1;
                    memcpy(c[j].number, v + i + 3, m);
                    c[j].number[m] = 0;
                }
            i += 3 + len;
        }
    }
    if ((v = qmi_tlv(p, n, (uint8_t)(num_tlv + 2), &l)) && l >= 1 && l >= 1u + 2u * v[0])
        for (unsigned k = 0; k < v[0]; k++)
            for (int j = 0; j < cnt; j++)
                if (c[j].id == v[1 + 2 * k] && v[2 + 2 * k] <= 1) c[j].alerting = (uint8_t)(v[2 + 2 * k] + 1);
    return cnt;
}

/* WMS EVENT_REPORT_IND (0x01) TLV 0x11 transfer-route MT message: ack_ind, transaction_id u32, format, len u16, data */
int qmi_parse_mt_sms(const uint8_t *p, size_t n, uint32_t *tid, uint8_t *ack_needed, uint8_t *pdu, unsigned *len)
{
    unsigned l;
    const uint8_t *v = qmi_tlv(p, n, 0x11, &l);
    if (!v || l < 8) return -1;
    unsigned dl = v[6] | v[7] << 8;
    if (8 + dl > l || dl > 255) return -1;
    *ack_needed = v[0] == 0;           /* 0 = ACK required */
    *tid = v[1] | v[2] << 8 | v[3] << 16 | (uint32_t)v[4] << 24;
    if (v[5] != 6) return -1;          /* 6 = GW point-to-point */
    memcpy(pdu, v + 8, dl);
    *len = dl;
    return 0;
}

/* 1 if t[0..len) is a complete SMS-DELIVER (or STATUS-REPORT) TPDU whose user data length matches len exactly */
int sms_tpdu_is_deliver(const uint8_t *t, unsigned len)
{
    if (len < 13) return 0;
    if ((t[0] & 3) == 2) return t[2] <= 20 && len >= 3u + 2 + (t[2] + 1) / 2 + 14;   /* STATUS-REPORT: loose */
    if ((t[0] & 3) != 0 || t[1] > 20) return 0;
    unsigned i = 1 + 2 + (t[1] + 1u) / 2;           /* OA */
    if (i + 10 > len) return 0;
    uint8_t dcs = t[i + 1];
    unsigned udl = t[i + 9], ud = i + 10, need;
    unsigned alpha = (dcs & 0xC0) == 0 ? (dcs >> 2) & 3 : (dcs & 0xF0) == 0xF0 ? (dcs >> 2) & 1 : (dcs & 0xC0) == 0xC0 ? ((dcs & 0x30) == 0x20 ? 2 : 0) : 1;
    need = alpha == 0 ? (udl * 7 + 7) / 8 : udl;
    return ud + need == len;
}

void modem_imsi_from_ef(const uint8_t *e, unsigned n, char *out)
{
    unsigned k = 0;
    for (unsigned i = 1; i <= e[0] && i < n && k < 15; i++) {
        unsigned lo = e[i] & 15, hi = e[i] >> 4;
        if (i > 1 && lo < 10) out[k++] = (char)('0' + lo);
        if (hi < 10 && k < 15) out[k++] = (char)('0' + hi);
    }
    out[k] = 0;
}

/* ------------------------------------------------------------------ MSM IPC router transport */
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
    struct msm_ipc_server_info srv_info[0];   /* flexible: the ioctl number encodes sizeof without it */
};
#define IPC_ROUTER_IOCTL_LOOKUP_SERVER _IOWR(0xC3, 2, struct server_lookup_args)

enum { SVC_DMS = 0x02, SVC_NAS = 0x03, SVC_WMS = 0x05, SVC_VOICE = 0x09, SVC_UIM = 0x0B };

static struct {
    bool on, calls, sms, answer, logev;
    char allow[24];             /* calls=..,allow=NUMBER: only this number may be dialled (tests) */
    bool ussd;                  /* --modem ...,ussd: USSD allowed */
    char ussd_allow[64];        /* ussd=CODE[:CODE...]: only these codes may be sent (tests) */
    uint16_t ussd_txn;          /* ORIG_USSD waiting for its response (the session's final answer) */
    uint16_t ussd_note[182];    /* a "no action required" indication during the session: the answer if the
                                   response carries none */
    unsigned ussd_note_len;
    bool mt_ims;                /* last transfer-route MT came over IMS: its ack needs the IMS flag */
    uint8_t smsc[12];           /* the real SIM's SMSC (GW address: len, TOA, BCD), from WMS GET_SMSC_ADDRESS; [0]=0 unknown */
    int poll_s;
    int fd;
    struct sockaddr_msm_ipc addr[16];
    bool have[16];
    pthread_t th;
    volatile bool stop;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    uint16_t txn;
    /* one synchronous request at a time from API callers */
    pthread_mutex_t req_mu;
    uint16_t wait_txn;
    bool wait_done;
    uint8_t wait_buf[1024];
    int wait_len;
    modem_status_t st;
    modem_call_t calls_now[4];
    int ncalls;
    modem_event_t evq[16];
    unsigned evh, evt;
} M = { .fd = -1, .poll_s = 5, .mu = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER,
        .req_mu = PTHREAD_MUTEX_INITIALIZER };

static void push_event(const modem_event_t *e)    /* M.mu held */
{
    if (M.evh - M.evt >= 16) M.evt++;             /* drop the oldest */
    M.evq[M.evh++ % 16] = *e;
}

bool modem_poll_event(modem_event_t *ev)
{
    pthread_mutex_lock(&M.mu);
    bool got = M.evt != M.evh;
    if (got) *ev = M.evq[M.evt++ % 16];
    pthread_mutex_unlock(&M.mu);
    return got;
}

void modem_get_status(modem_status_t *out)
{
    pthread_mutex_lock(&M.mu);
    *out = M.st;
    pthread_mutex_unlock(&M.mu);
}

static int lookup(int svc)
{
    union { struct server_lookup_args a; uint8_t raw[sizeof(struct server_lookup_args) + 4 * sizeof(struct msm_ipc_server_info)]; } u;
    struct server_lookup_args *a = &u.a;
    memset(&u, 0, sizeof u);
    a->port_name.service = (uint32_t)svc;
    a->num_entries_in_array = 4;
    if (ioctl(M.fd, IPC_ROUTER_IOCTL_LOOKUP_SERVER, a) < 0 || a->num_entries_found < 1) return -1;
    memset(&M.addr[svc], 0, sizeof M.addr[svc]);
    M.addr[svc].family = AF_MSM_IPC;
    M.addr[svc].address.addrtype = MSM_IPC_ADDR_ID;
    M.addr[svc].address.addr.port_addr.node_id = a->srv_info[0].node_id;
    M.addr[svc].address.addr.port_addr.port_id = a->srv_info[0].port_id;
    M.have[svc] = true;
    return 0;
}

static int qsend(int svc, uint16_t msg, const uint8_t *tlv, unsigned len, uint16_t *txn_out)
{
    if (!M.have[svc] && lookup(svc) < 0) return -1;
    uint8_t b[1024];
    if (len + 7 > sizeof b) return -1;
    uint16_t t = __atomic_add_fetch(&M.txn, 1, __ATOMIC_RELAXED);   /* no lock: called with M.mu held too */
    if (!t) t = __atomic_add_fetch(&M.txn, 1, __ATOMIC_RELAXED);
    b[0] = 0; b[1] = (uint8_t)t; b[2] = (uint8_t)(t >> 8); b[3] = (uint8_t)msg; b[4] = (uint8_t)(msg >> 8);
    b[5] = (uint8_t)len; b[6] = (uint8_t)(len >> 8);
    if (len) memcpy(b + 7, tlv, len);
    if (txn_out) *txn_out = t;
    if (sendto(M.fd, b, 7 + len, 0, (struct sockaddr *)&M.addr[svc], sizeof M.addr[svc]) < 0) return -1;
    return 0;
}

/* blocking request from any thread except the modem thread; resp gets the TLVs */
static int qreq_timeout(int svc, uint16_t msg, const uint8_t *tlv, unsigned len, uint8_t *resp, unsigned max, int secs);
static int qreq(int svc, uint16_t msg, const uint8_t *tlv, unsigned len, uint8_t *resp, unsigned max)
{
    return qreq_timeout(svc, msg, tlv, len, resp, max, 5);
}
static int qreq_timeout(int svc, uint16_t msg, const uint8_t *tlv, unsigned len, uint8_t *resp, unsigned max, int secs)
{
    if (M.fd < 0) return -1;
    pthread_mutex_lock(&M.req_mu);
    pthread_mutex_lock(&M.mu);
    M.wait_done = false;
    M.wait_txn = 0;
    pthread_mutex_unlock(&M.mu);
    uint16_t t;
    int rc = -1;
    if (qsend(svc, msg, tlv, len, &t) == 0) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += secs;
        pthread_mutex_lock(&M.mu);
        M.wait_txn = t;
        while (!M.wait_done && pthread_cond_timedwait(&M.cv, &M.mu, &ts) == 0) {}
        if (M.wait_done) {
            rc = M.wait_len < (int)max ? M.wait_len : (int)max;
            memcpy(resp, M.wait_buf, (size_t)rc);
        }
        M.wait_txn = 0;
        pthread_mutex_unlock(&M.mu);
    }
    pthread_mutex_unlock(&M.req_mu);
    if (rc < 0) LOGW("modem", "request svc %02x msg %04x: no response", svc, msg);
    return rc;
}

/* poll requests sent by the modem thread itself: remembered by txn, handled when the response arrives */
static struct { uint16_t txn, svc, msg; } inflight[8];
static void poll_send(int svc, uint16_t msg, const uint8_t *tlv, unsigned len)
{
    uint16_t t;
    if (qsend(svc, msg, tlv, len, &t) < 0) return;
    for (int i = 0; i < 8; i++)
        if (!inflight[i].txn) { inflight[i].txn = t; inflight[i].svc = (uint16_t)svc; inflight[i].msg = msg; return; }
}

static void status_changed(const modem_status_t *old)
{
    modem_status_t *s = &M.st;
    if (old->ps != s->ps || old->data != s->data || old->rat != s->rat)
        LOGI("modem", "data: ps_attach %d, radio if %d -> %s", s->ps, s->rat,
             (const char *[]){ "none", "G", "E", "3G", "4G" }[s->data >= 0 && s->data <= 4 ? s->data : 0]);
    if (old->reg != s->reg || old->mcc != s->mcc || old->mnc != s->mnc || old->bars != s->bars || old->sim != s->sim ||
        strcmp(old->long_name, s->long_name) || strcmp(old->spn, s->spn)) {
        modem_event_t e = { .kind = ME_STATUS };
        push_event(&e);
        LOGI("modem", "sim %d (pin tries %d), reg %d rat %d, PLMN %03u-%0*u '%s'/'%s' spn '%s', %d dBm = %d bars",
             s->sim, s->pin_retries, s->reg, s->rat, s->mcc, s->mnc_len, s->mnc, s->short_name, s->long_name, s->spn,
             s->rssi_dbm, s->bars);
    }
}

static void on_response(uint16_t txn, uint16_t svc, uint16_t msg, const uint8_t *p, size_t n)
{
    modem_status_t old = M.st, *s = &M.st;
    if (qmi_result(p, n) != 0) {
        if (log_once(0x4D4F44000000ull | (uint64_t)svc << 16 | msg))
            LOGI("modem", "svc %02x msg %04x: QMI error %d", svc, msg, qmi_result(p, n));
        if (svc == SVC_NAS && msg == 0x44) { s->spn[0] = s->short_name[0] = s->long_name[0] = 0; }
        return;
    }
    if (svc == SVC_NAS && msg == 0x24) {
        unsigned pm = s->mcc, pn = s->mnc;
        qmi_parse_serving_system(p, n, s);
        if ((s->mcc != pm || s->mnc != pn) && s->mcc && s->mcc != 0xFFFF) {
            uint8_t t[16], v[4] = { (uint8_t)s->mcc, (uint8_t)(s->mcc >> 8), (uint8_t)s->mnc, (uint8_t)(s->mnc >> 8) };
            poll_send(SVC_NAS, 0x44, t, qmi_put_tlv(t, 0x01, v, 4));
        }
    } else if (svc == SVC_NAS && msg == 0x20) {
        unsigned l;
        const uint8_t *v = qmi_tlv(p, n, 0x01, &l);
        if (v && l >= 2) { s->rssi_dbm = (int8_t)v[0]; s->bars = modem_bars(s->rssi_dbm); }
        if (s->rssi_dbm == 0 || s->rssi_dbm <= -120) poll_send(SVC_NAS, 0x4F, NULL, 0);   /* no measurement: per RAT */
    } else if (svc == SVC_NAS && msg == 0x4F) {
        qmi_parse_sig_info(p, n, s);
    } else if (svc == SVC_NAS && msg == 0x44) {
        qmi_parse_plmn_name(p, n, s);
    } else if (svc == SVC_WMS && msg == 0x22) {
        unsigned l;
        const uint8_t *v = qmi_tlv(p, n, 0x01, &l);   /* {tag, format, u16 len, data} */
        if (v && l >= 4 && v[1] == 6) {
            unsigned dl = v[2] | v[3] << 8;
            modem_event_t e = { .kind = ME_SMS };
            if (dl <= sizeof e.pdu && 4 + dl <= l) {
                memcpy(e.pdu, v + 4, dl);
                e.pdu_len = dl;
                e.sms_ack_needed = false;
                e.sms_smsc = true;
                push_event(&e);
                LOGI("modem", "stored MT SMS read: %u bytes (tag %u)", dl, v[0]);
            }
        }
        return;
    } else if (svc == SVC_UIM && msg == 0x2F) {
        int was = s->sim;
        qmi_parse_card_status(p, n, s);
        if (s->sim == MODEM_SIM_READY && (was != MODEM_SIM_READY || !s->imsi[0])) {
            /* READ_TRANSPARENT EF IMSI 6F07 under ADF USIM (3F00/7FFF), primary GW session */
            static const uint8_t t[] = { 0x01, 2, 0, 0, 0, 0x02, 7, 0, 0x07, 0x6F, 4, 0x00, 0x3F, 0xFF, 0x7F,
                                         0x03, 4, 0, 0, 0, 0, 0 };
            poll_send(SVC_UIM, 0x20, t, sizeof t);
        }
        if (!s->iccid[0]) {
            static const uint8_t t[] = { 0x01, 2, 0, 6, 0, 0x02, 5, 0, 0xE2, 0x2F, 2, 0x00, 0x3F, 0x03, 4, 0, 0, 0, 0, 0 };
            poll_send(SVC_UIM, 0x20, t, sizeof t);
        }
    } else if (svc == SVC_UIM && msg == 0x20) {
        unsigned l;
        const uint8_t *v = qmi_tlv(p, n, 0x11, &l);
        if (v && l >= 2) {
            unsigned dl = v[0] | v[1] << 8;
            if (dl + 2 <= l && dl == 9) modem_imsi_from_ef(v + 2, dl, s->imsi);
            else if (dl + 2 <= l && dl == 10) {
                unsigned k = 0;
                for (unsigned i = 0; i < 10; i++) {
                    unsigned lo = v[2 + i] & 15, hi = v[2 + i] >> 4;
                    if (lo < 10) s->iccid[k++] = (char)('0' + lo);
                    if (hi < 10) s->iccid[k++] = (char)('0' + hi);
                }
                s->iccid[k] = 0;
            }
            char m[32];
            if (dl == 9) LOGI("modem", "SIM IMSI %s", simcard_mask(s->imsi, m, sizeof m));
            if (dl == 10) LOGI("modem", "SIM ICCID %s", simcard_mask(s->iccid, m, sizeof m));
        }
    }
    status_changed(&old);
}

static bool voice_want, voice_on;
static void calls_changed(modem_call_t *c, int n)
{
    voice_want = false;
    for (int i = 0; i < n; i++)
        if (c[i].state == MC_ORIGINATING || c[i].state == MC_ALERTING || c[i].state == MC_CONVERSATION ||
            c[i].state == MC_CC_IN_PROGRESS || c[i].state == MC_HOLD) voice_want = true;
    modem_event_t e = { .kind = ME_CALLS, .ncalls = n };
    memcpy(e.calls, c, sizeof(modem_call_t) * (size_t)n);
    memcpy(M.calls_now, c, sizeof(modem_call_t) * (size_t)n);
    M.ncalls = n;
    push_event(&e);
    for (int i = 0; i < n; i++) {
        char m[48];
        LOGI("modem", "call %u: state %u dir %u type %u number %s pi %u", c[i].id, c[i].state, c[i].dir, c[i].type,
             c[i].number[0] ? simcard_mask(c[i].number, m, sizeof m) : "-", c[i].pi);
    }
}

/* ---- call end reasons ----
 * QMI VOICE end reasons (voice service enum: 0x00..0x7F modem/CDMA-style reasons, 0x81.. the 3GPP CC causes in
 * 24.008 order).  Seen on the 2780 (2026-12-09): 0x19 when this side ended the call, then 0x91 in the final
 * indication; 0x91 alone when the far end hung up — so 0x91 is treated as a normal clearing. */
unsigned qmi_end_reason_cause(unsigned r, const char **name)
{
    static const struct { uint16_t r; uint8_t cc; const char *n; } t[] = {
        { 0x00, 41, "OFFLINE" },        { 0x15, 41, "NO_SERVICE" },     { 0x16, 41, "FADE (radio link lost)" },
        { 0x17, 31, "INTERCEPT" },      { 0x18, 34, "REORDER" },        { 0x19, 16, "RELEASE_NORMAL" },
        { 0x1A, 88, "SO_REJECT" },      { 0x1B, 16, "INCOMING_CALL" },  { 0x1C, 16, "ALERT_STOP" },
        { 0x1D, 16, "CLIENT_END" },     { 0x1E, 41, "ACTIVATION" },     { 0x1F, 41, "MC_ABORT" },
        { 0x22, 41, "UIM_NOT_PRESENT" },{ 0x24, 41, "ACCESS_FAILURE" }, { 0x2D, 41, "NO_CDMA_SERVICE" },
        { 0x81, 1, "UNASSIGNED_NUMBER" },               { 0x82, 3, "NO_ROUTE_TO_DESTINATION" },
        { 0x83, 6, "CHANNEL_UNACCEPTABLE" },            { 0x84, 8, "OPERATOR_DETERMINED_BARRING" },
        { 0x85, 16, "NORMAL_CALL_CLEARING" },           { 0x86, 17, "USER_BUSY" },
        { 0x87, 18, "NO_USER_RESPONDING" },             { 0x88, 19, "USER_ALERTING_NO_ANSWER" },
        { 0x89, 21, "CALL_REJECTED" },                  { 0x8A, 22, "NUMBER_CHANGED" },
        { 0x8B, 25, "PREEMPTION" },                     { 0x8C, 27, "DESTINATION_OUT_OF_ORDER" },
        { 0x8D, 28, "INVALID_NUMBER_FORMAT" },          { 0x8E, 29, "FACILITY_REJECTED" },
        { 0x8F, 30, "RESP_TO_STATUS_ENQUIRY" },         { 0x90, 31, "NORMAL_UNSPECIFIED" },
        { 0x91, 16, "0x91 (normal hang-up as seen on the 2780; enum: NO_CIRCUIT_AVAILABLE)" },
        { 0x92, 38, "NETWORK_OUT_OF_ORDER" },           { 0x93, 41, "TEMPORARY_FAILURE" },
        { 0x94, 42, "SWITCHING_EQUIPMENT_CONGESTION" }, { 0x95, 43, "ACCESS_INFORMATION_DISCARDED" },
        { 0x96, 44, "REQUESTED_CHANNEL_NOT_AVAILABLE" },{ 0x97, 47, "RESOURCES_UNAVAILABLE" },
        { 0x99, 50, "FACILITY_NOT_SUBSCRIBED" },        { 0x9A, 55, "INCOMING_CALLS_BARRED_IN_CUG" },
        { 0x9D, 63, "SERVICE_OPTION_NOT_AVAILABLE" },   { 0x9E, 68, "ACM_LIMIT_EXCEEDED" },
    };
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++)
        if (t[i].r == r) { *name = t[i].n; return t[i].cc; }
    *name = "(unknown)";
    return 31;
}

/* ---- USSD ---- */
int qmi_ussd_text(const uint8_t *p, size_t n, uint8_t uss_tlv, uint16_t *out, unsigned max)
{
    /* UTF-16 TLV: shape {n, 2n bytes}, any type >= 0x10 except the USS info one */
    for (size_t i = 0; i + 3 <= n;) {
        unsigned t = p[i], l = p[i + 1] | p[i + 2] << 8;
        const uint8_t *v = p + i + 3;
        if (i + 3 + l > n) break;
        if (t >= 0x10 && t != uss_tlv && l >= 3 && v[0] && l == 1u + 2u * v[0]) {
            unsigned k = v[0] < max ? v[0] : max;
            for (unsigned c = 0; c < k; c++) out[c] = (uint16_t)(v[1 + 2 * c] | v[2 + 2 * c] << 8);
            return (int)k;
        }
        i += 3 + l;
    }
    unsigned l;
    const uint8_t *v = qmi_tlv(p, n, uss_tlv, &l);
    if (!v || l < 2 || 2u + v[1] > l) return -1;
    unsigned dl = v[1], k = 0;
    if (v[0] == 3) {                                   /* UCS2: byte order by where the zero/high bytes are */
        unsigned be = 0, le = 0;
        for (unsigned c = 0; c + 1 < dl; c += 2) { be += v[2 + c] < 0x20; le += v[3 + c] < 0x20; }
        for (unsigned c = 0; c + 1 < dl && k < max; c += 2)
            out[k++] = be >= le ? (uint16_t)(v[2 + c] << 8 | v[3 + c]) : (uint16_t)(v[2 + c] | v[3 + c] << 8);
    } else {
        for (unsigned c = 0; c < dl && k < max; c++) out[k++] = v[2 + c];
    }
    return (int)k;
}

static void ussd_log_tlvs(const char *what, const uint8_t *p, size_t n)
{
    char s[160];
    unsigned o = 0;
    for (size_t i = 0; i + 3 <= n && o < sizeof s - 16;) {
        unsigned t = p[i], l = p[i + 1] | p[i + 2] << 8;
        o += (unsigned)snprintf(s + o, sizeof s - o, " %02x:%u", t, l);
        if (t == 0x01 && l == 1) o += (unsigned)snprintf(s + o, sizeof s - o, "=%u", p[i + 3]);
        i += 3 + l;
    }
    s[o] = 0;
    LOGI("modem", "%s, TLVs (type:len)%s", what, s);
}

/* ORIG_USSD response = the end of the session: the network's final answer, or a failure */
static void ussd_orig_done(const uint8_t *p, size_t n)
{
    modem_event_t e = { .kind = ME_USSD };
    int err = qmi_result(p, n);
    ussd_log_tlvs("USSD request response", p, n);
    int k = qmi_ussd_text(p, n, 0x12, e.ussd, 182);
    if (k <= 0 && M.ussd_note_len) { memcpy(e.ussd, M.ussd_note, M.ussd_note_len * 2); k = (int)M.ussd_note_len; }
    M.ussd_note_len = 0;
    unsigned l;
    const uint8_t *v = qmi_tlv(p, n, 0x10, &l);
    unsigned cause = v && l >= 2 ? (unsigned)(v[0] | v[1] << 8) : 0;
    e.ussd_kind = k > 0 ? MU_FINAL : MU_END;
    e.ussd_len = k > 0 ? (unsigned)k : 0;
    LOGI("modem", "USSD session over: %s (QMI error %d, failure cause %u), %u characters", k > 0 ? "answer" : "no answer",
         err, cause, e.ussd_len);
    push_event(&e);
}

static int ussd_send(uint16_t msg, const char *s, unsigned n, uint16_t *txn)
{
    uint8_t v[2 + 64], t[80];
    unsigned k = 0;
    if (s) {
        if (n > 64) n = 64;
        v[0] = 1; v[1] = (uint8_t)n;                      /* DCS ASCII */
        memcpy(v + 2, s, n);
        k = qmi_put_tlv(t, 0x01, v, 2 + n);
    }
    uint16_t tx = 0;
    pthread_mutex_lock(&M.mu);
    int rc = qsend(SVC_VOICE, msg, t, k, &tx);
    if (txn && rc == 0) *txn = tx;
    pthread_mutex_unlock(&M.mu);
    return rc;
}

int modem_ussd_orig(const char *s, unsigned n)
{
    if (!M.ussd || M.fd < 0 || !n) return -1;
    if (M.ussd_allow[0]) {
        char code[65];
        snprintf(code, sizeof code, "%.*s", (int)n, s);
        bool ok = false;
        char lst[64], *sv = NULL;
        snprintf(lst, sizeof lst, "%s", M.ussd_allow);
        for (char *c = strtok_r(lst, ":", &sv); c && !ok; c = strtok_r(NULL, ":", &sv)) ok = !strcmp(c, code);
        if (!ok) { LOGW("modem", "USSD refused: not an allowed test code"); return -1; }
    }
    if (M.ussd_txn) { LOGW("modem", "USSD: a session is still open, cancelling it first"); ussd_send(0x3C, NULL, 0, NULL); }
    M.ussd_note_len = 0;
    uint16_t tx = 0;
    if (ussd_send(0x3A, s, n, &tx)) return -1;
    M.ussd_txn = tx;
    LOGI("modem", "USSD request sent (%u characters)", n);
    return 0;
}

int modem_ussd_answer(const char *s, unsigned n)
{
    if (!M.ussd || M.fd < 0) return -1;
    LOGI("modem", "USSD menu answer sent (%u characters)", n);
    return ussd_send(0x3B, s, n, NULL);
}

int modem_ussd_cancel(void)
{
    if (!M.ussd || M.fd < 0) return -1;
    LOGI("modem", "USSD session cancelled");
    return ussd_send(0x3C, NULL, 0, NULL);
}

/* indications received, per service/message (logged at exit: what keeps waking the phone) */
static struct { uint8_t svc; uint16_t msg; unsigned n; } ind_count[24];
static void count_indication(int svc, uint16_t msg)
{
    for (unsigned i = 0; i < ARRAY_SIZE(ind_count); i++) {
        if (ind_count[i].n && (ind_count[i].svc != svc || ind_count[i].msg != msg)) continue;
        ind_count[i].svc = (uint8_t)svc;
        ind_count[i].msg = msg;
        ind_count[i].n++;
        return;
    }
}

static void on_indication(int svc, uint16_t msg, const uint8_t *p, size_t n)
{
    count_indication(svc, msg);
    if (M.logev) LOGI("modem", "indication svc %02x msg %04x (%zu bytes)", svc, msg, n);
    if (svc == SVC_VOICE && (msg == 0x3E || msg == 0x3D) && M.ussd) {
        modem_event_t e = { .kind = ME_USSD };
        unsigned l;
        const uint8_t *v = qmi_tlv(p, n, 0x01, &l);
        unsigned type = v && l >= 1 ? v[0] : 1;          /* 1 = no action required, 2 = action required */
        int k = msg == 0x3E ? qmi_ussd_text(p, n, 0x10, e.ussd, 182) : -1;
        ussd_log_tlvs(msg == 0x3E ? "USSD indication" : "USSD release indication", p, n);
        if (msg == 0x3D) {
            e.ussd_kind = MU_END;
        } else if (type == 2) {
            e.ussd_kind = MU_MENU;
        } else if (M.ussd_txn) {                          /* during our request: keep it as the possible answer */
            if (k > 0) { memcpy(M.ussd_note, e.ussd, (size_t)k * 2); M.ussd_note_len = (unsigned)k; }
            return;
        } else {
            e.ussd_kind = MU_NOTIFY;
        }
        e.ussd_len = k > 0 ? (unsigned)k : 0;
        LOGI("modem", "USSD from the network: %s, %u characters", e.ussd_kind == MU_MENU ? "menu (answer expected)" :
             e.ussd_kind == MU_NOTIFY ? "notification" : "released", e.ussd_len);
        push_event(&e);
        return;
    }
    if (svc == SVC_VOICE && msg == 0x2E) {
        modem_call_t c[4];
        int k = qmi_parse_calls(p, n, 0x01, 0x10, c, 4);
        unsigned l;
        const uint8_t *v = qmi_tlv(p, n, 0x14, &l);   /* call end reasons: n, {id, u16 reason} */
        for (unsigned i = 0; v && l >= 1 && i < v[0] && 1 + 3 * i + 3 <= l; i++) {
            unsigned id = v[1 + 3 * i], r = v[2 + 3 * i] | v[3 + 3 * i] << 8;
            const char *nm;
            unsigned cc = qmi_end_reason_cause(r, &nm);
            LOGI("modem", "call %u ended: QMI end reason 0x%04x %s -> CC cause %u", id, r, nm, cc);
            for (int j = 0; j < k; j++) if (c[j].id == id) c[j].end_reason = (uint16_t)r;
        }
        for (int j = 0; j < k; j++)
            if (c[j].state == MC_ALERTING || c[j].state == MC_ORIGINATING) {
                /* diagnostics for MO calls: which TLVs the modem gives (ids only, no numbers) */
                char ids[96] = "";
                size_t o = 0, i = 0;
                while (i + 3 <= n && o + 4 < sizeof ids) {
                    unsigned tl = p[i + 1] | p[i + 2] << 8;
                    o += (size_t)snprintf(ids + o, sizeof ids - o, " %02x", p[i]);
                    i += 3 + tl;
                }
                LOGI("modem", "call %u state %u: TLVs%s, alerting type %s", c[j].id, c[j].state, ids,
                     c[j].alerting == 2 ? "remote (in band)" : c[j].alerting == 1 ? "local" : "not given");
                break;
            }
        calls_changed(c, k);
    } else if (svc == SVC_WMS && msg == 0x01) {
        modem_event_t e = { .kind = ME_SMS };
        uint32_t tid; uint8_t ack;
        unsigned l;
        const uint8_t *v;
        if (qmi_parse_mt_sms(p, n, &tid, &ack, e.pdu, &e.pdu_len) == 0) {
            LOGI("modem", "MT SMS: %u bytes, ack %s (tid %u)", e.pdu_len, ack ? "needed" : "not needed", tid);
            e.sms_tid = tid;
            e.sms_ack_needed = ack;
            e.sms_ims = (v = qmi_tlv(p, n, 0x16, &l)) && l >= 1 && v[0];
            e.sms_smsc = false;           /* transfer route: TPDU only (the SMSC comes in TLV 0x15) */
            LOGI("modem", "MT SMS: first octet %02x, starts like %s, via %s", e.pdu[0],
                 sms_tpdu_is_deliver(e.pdu, e.pdu_len) ? "a bare DELIVER" : "an SMSC + DELIVER", e.sms_ims ? "IMS" : "CS/SGs");
            M.mt_ims = e.sms_ims;
            push_event(&e);      /* acked by the cell bridge once EL71 has it (modem_sms_ack), --modem ...,sms */
        } else if ((v = qmi_tlv(p, n, 0x10, &l)) && l >= 5) {
            /* stored by the modem (route "store and notify"): read it (RAW_READ 0x22, not deleted, tag not changed) */
            uint8_t t[16], rv[5] = { v[0], v[1], v[2], v[3], v[4] };
            LOGI("modem", "MT SMS stored by the modem (storage %u index %u): reading it", v[0], v[1] | v[2] << 8 | v[3] << 16 | (unsigned)v[4] << 24);
            if (M.sms) poll_send(SVC_WMS, 0x22, t, qmi_put_tlv(t, 0x01, rv, 5));
        }
    }
}

static int svc_of_addr(const struct sockaddr_msm_ipc *a)
{
    for (int s = 0; s < 16; s++)
        if (M.have[s] && M.addr[s].address.addr.port_addr.node_id == a->address.addr.port_addr.node_id &&
            M.addr[s].address.addr.port_addr.port_id == a->address.addr.port_addr.port_id) return s;
    return -1;
}

static void register_indications(void)
{
    uint8_t t[32], one = 1;
    unsigned k = 0;
    k += qmi_put_tlv(t + k, 0x13, &one, 1);          /* VOICE_INDICATION_REGISTER: call events */
    if (M.ussd) k += qmi_put_tlv(t + k, 0x16, &one, 1);   /* ... USSD notifications (USSD_IND 0x3E, RELEASE 0x3D) */
    poll_send(SVC_VOICE, 0x03, t, k);
    k = qmi_put_tlv(t, 0x10, &one, 1);                /* WMS_SET_EVENT_REPORT: new MT message */
    poll_send(SVC_WMS, 0x01, t, k);
    poll_send(SVC_VOICE, 0x2F, NULL, 0);              /* GET_ALL_CALL_INFO: calls already up */
    /* NAS_INDICATION_REGISTER: everything this client would get by default OFF.  The bridge reads the network state
     * by polling (only while EL71 is busy) and uses no NAS indication; each one is a wakeup of the suspended phone
     * (modem_IPCRTR wakeup source).  Off: system selection pref 0x10, serving system 0x13, network time 0x17, system
     * info 0x18, signal info 0x19, error rate 0x1A, current PLMN name 0x1E. */
    static const uint8_t off_tlv[] = { 0x10, 0x13, 0x17, 0x18, 0x19, 0x1A, 0x1E };
    uint8_t zero = 0;
    k = 0;
    for (unsigned i = 0; i < sizeof off_tlv; i++) k += qmi_put_tlv(t + k, off_tlv[i], &zero, 1);
    poll_send(SVC_NAS, 0x03, t, k);
}

void pm_activity(const char *why);
bool pm_idle(void);
static void *modem_thread(void *arg)
{
    time_t next = 0;
    bool was_idle = false;
    while (!M.stop) {
        time_t now = time(NULL);
        /* power (dev/pm.c): no status polls while the system may sleep (each answer is a wakeup event that aborts the
         * next suspend); one right away when EL71 is busy again (signal / network state fresh at once) */
        bool idle = pm_idle();
        if (was_idle && !idle) next = 0;
        was_idle = idle;
        if (now >= next && !idle) {
            next = now + M.poll_s;
            poll_send(SVC_UIM, 0x2F, NULL, 0);
            poll_send(SVC_NAS, 0x24, NULL, 0);
            poll_send(SVC_NAS, 0x20, NULL, 0);
        }
        struct pollfd pf = { M.fd, POLLIN, 0 };
        if (poll(&pf, 1, 250) <= 0) continue;
        uint8_t b[2048];
        struct sockaddr_msm_ipc from;
        socklen_t fl = sizeof from;
        int r = (int)recvfrom(M.fd, b, sizeof b, 0, (struct sockaddr *)&from, &fl);
        if (r < 7) continue;
        /* power (dev/pm.c): an unsolicited indication (incoming call, SMS, USSD, network) may have woken the system:
         * stay up until EL71 has handled it; responses to the 5 s status polls do not count */
        if (b[0] == 4) pm_activity("modem");
        uint16_t txn = b[1] | b[2] << 8, msg = b[3] | b[4] << 8;
        unsigned len = b[5] | b[6] << 8;
        if (len > (unsigned)r - 7) len = (unsigned)r - 7;
        int svc = svc_of_addr(&from);
        pthread_mutex_lock(&M.mu);
        if (b[0] == 2) {
            if (M.ussd_txn && txn == M.ussd_txn && msg == 0x3A) {
                M.ussd_txn = 0;
                ussd_orig_done(b + 7, len);
            } else if (svc == SVC_VOICE && (msg == 0x3B || msg == 0x3C)) {
                int e = qmi_result(b + 7, len);
                LOGI("modem", "USSD %s: %s (QMI error %d)", msg == 0x3B ? "answer" : "cancel", e ? "refused" : "accepted", e);
                if (e && msg == 0x3B) { modem_event_t ev = { .kind = ME_USSD, .ussd_kind = MU_END }; push_event(&ev); }
            } else if (M.wait_txn && txn == M.wait_txn) {
                memcpy(M.wait_buf, b + 7, len < sizeof M.wait_buf ? len : sizeof M.wait_buf);
                M.wait_len = (int)len;
                M.wait_done = true;
                pthread_cond_broadcast(&M.cv);
            } else {
                for (int i = 0; i < 8; i++)
                    if (inflight[i].txn == txn && inflight[i].msg == msg) {
                        on_response(txn, inflight[i].svc, msg, b + 7, len);
                        if (inflight[i].svc == SVC_VOICE && msg == 0x2F) {
                            modem_call_t c[4];
                            int k = qmi_parse_calls(b + 7, len, 0x10, 0x11, c, 4);
                            if (k) calls_changed(c, k);
                        }
                        inflight[i].txn = 0;
                        break;
                    }
            }
        } else if (b[0] == 4 && svc >= 0) {
            on_indication(svc, msg, b + 7, len);
        }
        pthread_mutex_unlock(&M.mu);
        /* call audio (Nokia voice path) only for calls this bridge may control */
        if (M.calls && voice_want != voice_on) { voice_on = voice_want; modem_voice_path(voice_on); }
    }
    if (voice_on) { modem_voice_path(false); modem_voice_path_wait_off(3000); }
    return NULL;
}

/* ------------------------------------------------------------------ call / SMS control (gated) */
static int simple_result(int n, const uint8_t *r, const char *what)
{
    if (n < 0) return -1;
    int e = qmi_result(r, (size_t)n);
    if (e) LOGW("modem", "%s: QMI error %d", what, e);
    return e ? -1 : 0;
}

int modem_dial(const char *number, uint8_t *call_id)
{
    if (!M.calls || M.fd < 0) return -1;
    if (M.allow[0] && strcmp(number, M.allow)) { LOGW("modem", "dial refused: not the allowed test number"); return -1; }
    uint8_t t[96], r[256];
    unsigned l = (unsigned)strnlen(number, 80);
    int n = qreq(SVC_VOICE, 0x20, t, qmi_put_tlv(t, 0x01, number, l), r, sizeof r);
    if (simple_result(n, r, "dial")) {          /* QMI error already logged; also the call end reason if given */
        unsigned el;
        const uint8_t *ev = n > 0 ? qmi_tlv(r, (size_t)n, 0x11, &el) : NULL;
        if (ev && el >= 2) LOGW("modem", "dial failed: end reason 0x%04x", ev[0] | ev[1] << 8);
        return -1;
    }
    unsigned tl;
    const uint8_t *v = qmi_tlv(r, (size_t)n, 0x10, &tl);
    if (call_id) *call_id = v && tl ? v[0] : 0;
    return 0;
}
int modem_answer(uint8_t id)
{
    if (!M.answer || M.fd < 0) { LOGW("modem", "answer refused (--modem without answer)"); return -1; }
    uint8_t t[8], r[64];
    int n = qreq(SVC_VOICE, 0x22, t, qmi_put_tlv(t, 0x01, &id, 1), r, sizeof r);
    return simple_result(n, r, "answer");
}
int modem_hangup(uint8_t id)
{
    if (!M.calls || M.fd < 0) return -1;
    uint8_t t[8], r[64];
    int n = qreq(SVC_VOICE, 0x21, t, qmi_put_tlv(t, 0x01, &id, 1), r, sizeof r);
    return simple_result(n, r, "end call");
}
/* the real SIM's phonebook, read only: UIM READ_RECORD 0x21 of EF ADN, record by record (blocking, thread F at the
 * virtual card's power-on).  Tried in turn: DF TELECOM 3F00/7F10/6F3A (card session), the USIM phonebook
 * 3F00/7FFF/5F3A/4F3A (GW provisioning session).  cb gets every record; returns records read, -1 none. */
int modem_read_adn(int (*cb)(const uint8_t *rec, unsigned len, void *o), void *o, unsigned max)
{
    if (M.fd < 0 || !M.st.up) return -1;
    static const struct { uint8_t session; uint16_t file; uint8_t plen; uint8_t path[6]; const char *name; } where[] = {
        { 6, 0x6F3A, 4, { 0x00, 0x3F, 0x10, 0x7F }, "DF TELECOM" },
        { 0, 0x4F3A, 6, { 0x00, 0x3F, 0xFF, 0x7F, 0x3A, 0x5F }, "USIM phonebook" },
    };
    for (unsigned w = 0; w < sizeof where / sizeof where[0]; w++) {
        unsigned got = 0;
        for (unsigned rec = 1; rec <= max; rec++) {
            uint8_t t[40], r[300], ses[2] = { where[w].session, 0 }, fid[9], rr[4] = { (uint8_t)rec, (uint8_t)(rec >> 8), 0, 0 };
            fid[0] = (uint8_t)where[w].file; fid[1] = (uint8_t)(where[w].file >> 8); fid[2] = where[w].plen;
            memcpy(fid + 3, where[w].path, where[w].plen);
            unsigned k = qmi_put_tlv(t, 0x01, ses, 2);
            k += qmi_put_tlv(t + k, 0x02, fid, 3u + where[w].plen);
            k += qmi_put_tlv(t + k, 0x03, rr, 4);
            int n = qreq(SVC_UIM, 0x21, t, k, r, sizeof r);
            unsigned l;
            const uint8_t *v = n > 0 && !qmi_result(r, (size_t)n) ? qmi_tlv(r, (size_t)n, 0x11, &l) : NULL;
            if (!v || l < 2 || (unsigned)(v[0] | v[1] << 8) + 2 > l || (v[0] | v[1] << 8) < 14) break;
            cb(v + 2, v[0] | v[1] << 8, o);
            got++;
        }
        LOGI("modem", "SIM phonebook (%s): %u records read", where[w].name, got);
        if (got) return (int)got;
    }
    return -1;
}

/* VOICE MANAGE_CALLS 0x31, TLV 0x01 sups type 0x03 = hold the active call / make the held one active (one call:
 * hold or retrieve it) */
int modem_hold(bool hold)
{
    if (!M.calls || M.fd < 0) return -1;
    uint8_t t[8], r[64], v = 0x03;
    int n = qreq(SVC_VOICE, 0x31, t, qmi_put_tlv(t, 0x01, &v, 1), r, sizeof r);
    LOGI("modem", "%s requested", hold ? "hold" : "retrieve");
    return simple_result(n, r, hold ? "hold" : "retrieve");
}
int modem_dtmf(uint8_t id, char digit, bool start)
{
    if (!M.calls || M.fd < 0) return -1;
    uint8_t t[8], r[64], v[2] = { id, (uint8_t)digit };
    int n = start ? qreq(SVC_VOICE, 0x29, t, qmi_put_tlv(t, 0x01, v, 2), r, sizeof r)
                  : qreq(SVC_VOICE, 0x2A, t, qmi_put_tlv(t, 0x01, v, 1), r, sizeof r);
    return simple_result(n, r, "dtmf");
}
int modem_sms_send(const uint8_t *pdu, unsigned len)
{
    unsigned mr, cause;
    return modem_sms_send_ex(pdu, len, &mr, &cause) ? -1 : 0;
}

/* WMS RAW_SEND (0x20): TLV 0x01 {format 6 = GSM/WCDMA point-to-point, u16 len, SMSC address + TPDU}.  The response
 * comes when the network has answered the submit (seconds): 0x01 u16 message id, on failure 0x10 u16 cause code,
 * 0x11 u8 error class, 0x12 GW cause info {u16 RP cause, u8 TP cause}.  Blocking: call it off thread F. */
int modem_sms_send_ex(const uint8_t *pdu, unsigned len, unsigned *mr, unsigned *rp_cause)
{
    *mr = 0; *rp_cause = 0;
    if (!M.sms || M.fd < 0 || len > 250) return -1;
    if (M.allow[0]) {      /* tests: only the allowed number (TP-DA of the SMS-SUBMIT, compared by its last 9 digits) */
        unsigned sl = pdu[0] + 1u, nd = len > sl + 2 ? pdu[sl + 2] : 0;   /* SMSC, first octet, MR, DA length */
        char da[24]; unsigned k = 0;
        for (unsigned j = 0; j < nd && k < sizeof da - 1 && sl + 4 + j / 2 < len; j++) {
            uint8_t b = pdu[sl + 4 + j / 2];
            unsigned dgt = j & 1 ? b >> 4 : b & 15;
            da[k++] = (char)(dgt < 10 ? '0' + dgt : '?');
        }
        da[k] = 0;
        size_t la = strlen(M.allow);
        if (k < 9 || la < 9 || strcmp(da + k - 9, M.allow + la - 9)) {
            LOGW("modem", "SMS refused: not the allowed test number");
            return -1;
        }
    }
    /* the SIM's SMSC, read once (WMS GET_SMSC_ADDRESS 0x34, read-only): with the "default SMSC" prefix (00) the
     * network answered RP cause 69 (2026-12-09), so the address goes into the PDU as a phone's own stack does */
    if (!M.smsc[0]) {
        uint8_t r0[96];
        int n0 = qreq(SVC_WMS, 0x34, NULL, 0, r0, sizeof r0);
        unsigned l0;
        const uint8_t *a = n0 > 0 && !qmi_result(r0, (size_t)n0) ? qmi_tlv(r0, (size_t)n0, 0x01, &l0) : NULL;
        if (a && l0 >= 4 && a[3] && 4u + a[3] <= l0) {           /* char type[3] ("145"/"129"), u8 len, digits */
            const char *d = (const char *)a + 4;
            unsigned nd = a[3], k = 0;
            if (*d == '+') { d++; nd--; }
            uint8_t bcd[10] = { 0 };
            for (unsigned j = 0; j < nd && j < 20; j++, k++)
                bcd[j / 2] |= (uint8_t)((d[j] - '0') << ((j & 1) * 4));
            if (k & 1) bcd[k / 2] |= 0xF0;
            M.smsc[0] = (uint8_t)(1 + (k + 1) / 2);
            M.smsc[1] = (a[0] == '1' && a[1] == '4' && a[2] == '5') || *(const char *)(a + 4) == '+' ? 0x91 : 0x81;
            memcpy(M.smsc + 2, bcd, (k + 1) / 2);
            LOGI("modem", "SIM SMSC: %u digits, type %c%c%c", k, a[0], a[1], a[2]);
        } else {
            LOGW("modem", "SMSC address not readable (%d); sending with the default-SMSC prefix", n0);
        }
    }
    /* layout: SMSC + TPDU (GSM 07.05 PDU), as qcrild sends it (sniffed 2026-12-09: "00" default SMSC + TPDU, plus
     * TLV 0x13 = 0); a bare TPDU is refused by this modem (QMI error 48) but kept as a fallback for other modems.
     * (RP cause 69 seen first was the operator refusing a SIM without credit.) */
    static int good = -1;
    uint8_t lay[2][270];
    unsigned ll[2];
    unsigned sl = pdu[0] + 1u;
    if (sl >= len) return -1;
    ll[0] = len - sl;
    memcpy(lay[0], pdu + sl, ll[0]);
    if (pdu[0] == 0 && M.smsc[0] && len + M.smsc[0] <= 250) {
        memcpy(lay[1], M.smsc, M.smsc[0] + 1u);
        memcpy(lay[1] + M.smsc[0] + 1, pdu + 1, len - 1);
        ll[1] = len + M.smsc[0];
    } else {
        memcpy(lay[1], pdu, len);
        ll[1] = len;
    }
    for (int k2 = 0; k2 < 2; k2++) {
        int which = good >= 0 ? good : 1 - k2;       /* SMSC + TPDU first (what qcrild does), then bare */
        if (good >= 0 && k2) break;
        uint8_t v[280], t[290], r[128];
        v[0] = 6; v[1] = (uint8_t)ll[which]; v[2] = (uint8_t)(ll[which] >> 8);
        memcpy(v + 3, lay[which], ll[which]);
        int n = qreq_timeout(SVC_WMS, 0x20, t, qmi_put_tlv(t, 0x01, v, ll[which] + 3), r, sizeof r, 60);
        if (n < 0) { *rp_cause = 41; return -2; }
        unsigned l;
        const uint8_t *x;
        if ((x = qmi_tlv(r, (size_t)n, 0x01, &l)) && l >= 2) *mr = x[0] | x[1] << 8;
        int e = qmi_result(r, (size_t)n);
        const char *nm = which ? "SMSC + TPDU" : "bare TPDU";
        if (!e) { LOGI("modem", "SMS sent (message id %u, %s)", *mr, nm); good = which; return 0; }
        unsigned code = 0, cls = 0, rp = 0, tp = 0;
        if ((x = qmi_tlv(r, (size_t)n, 0x10, &l)) && l >= 2) code = x[0] | x[1] << 8;
        if ((x = qmi_tlv(r, (size_t)n, 0x11, &l)) && l >= 1) cls = x[0];
        if ((x = qmi_tlv(r, (size_t)n, 0x12, &l)) && l >= 3) { rp = x[0] | x[1] << 8; tp = x[2]; }
        LOGW("modem", "SMS not sent (%s): QMI error %d, cause code %u, class %u, RP cause %u, TP cause %u",
             nm, e, code, cls, rp, tp);
        *rp_cause = rp && rp < 128 ? rp : 41;
    }
    return -2;
}

/* WMS SEND_ACK (0x37): TLV 0x01 {u32 transaction id, u8 protocol 1 = GSM/WCDMA, u8 success}; on failure TLV 0x11
 * {u8 RP cause, u8 TP cause} */
int modem_sms_ack(uint32_t tid, bool ok, unsigned rp_cause)
{
    if (!M.sms || M.fd < 0) return -1;
    uint8_t t[32], r[64], v[6] = { (uint8_t)tid, (uint8_t)(tid >> 8), (uint8_t)(tid >> 16), (uint8_t)(tid >> 24), 1, ok };
    unsigned k = qmi_put_tlv(t, 0x01, v, 6);
    if (!ok) { uint8_t f[2] = { (uint8_t)(rp_cause ? rp_cause : 22), 0xD3 }; k += qmi_put_tlv(t + k, 0x11, f, 2); }
    { uint8_t ims = M.mt_ims; k += qmi_put_tlv(t + k, 0x12, &ims, 1); }   /* qcrild always sends it */
    int n = qreq(SVC_WMS, 0x37, t, k, r, sizeof r);
    int rc = simple_result(n, r, "sms ack");
    LOGI("modem", "MT SMS tid %u acknowledged to the network: %s%s", tid, ok ? "delivered" : "not delivered", rc ? " (ack failed)" : "");
    return rc;
}

/* ------------------------------------------------------------------ device */
static int modem_init(void)
{
    const char *o = modem_opt ? modem_opt : "off";
    if (!strcmp(o, "off")) return 0;
    char buf[256], *save = NULL;
    snprintf(buf, sizeof buf, "%s", o);
    for (char *t = strtok_r(buf, ",", &save); t; t = strtok_r(NULL, ",", &save)) {
        if (!strcmp(t, "on")) M.on = true;
        else if (!strcmp(t, "calls")) M.on = M.calls = true;
        else if (!strcmp(t, "sms")) M.on = M.sms = true;
        else if (!strcmp(t, "ussd")) M.on = M.ussd = true;
        else if (!strncmp(t, "ussd=", 5)) { M.on = M.ussd = true; snprintf(M.ussd_allow, sizeof M.ussd_allow, "%s", t + 5); }
        else if (!strcmp(t, "answer")) M.on = M.calls = M.answer = true;
        else if (!strcmp(t, "log")) M.logev = true;
        else if (!strncmp(t, "allow=", 6)) snprintf(M.allow, sizeof M.allow, "%s", t + 6);
        else if (!strncmp(t, "voice=", 6)) setenv("EL71_VOICE_SH", t + 6, 1);
        else if (!strncmp(t, "poll=", 5)) M.poll_s = atoi(t + 5) > 0 ? atoi(t + 5) : 5;
        else LOGW("modem", "--modem: unknown item '%s'", t);
    }
    if (!M.on) return 0;
    M.fd = socket(AF_MSM_IPC, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (M.fd < 0) { LOGW("modem", "no MSM IPC router (%s): modem bridge off", strerror(errno)); return 0; }
    if (lookup(SVC_NAS) < 0) {
        /* IPC router security rules may want the radio groups (qcrild runs as radio) */
        gid_t g[] = { 1000, 1001, 3003, 3004 };
        if (setgroups(4, g) == 0) LOGI("modem", "joined groups system/radio/inet/net_raw for the IPC router");
        if (lookup(SVC_NAS) < 0) { LOGW("modem", "QMI NAS service not found: modem bridge off"); close(M.fd); M.fd = -1; return 0; }
    }
    lookup(SVC_DMS); lookup(SVC_UIM); lookup(SVC_VOICE); lookup(SVC_WMS);
    M.st.up = true;
    LOGI("modem", "QMI bridge up (calls %s, sms %s, ussd %s%s%s, poll %d s)", M.calls ? "ALLOWED" : "off", M.sms ? "ALLOWED" : "off",
         M.ussd ? "ALLOWED" : "off", M.ussd_allow[0] ? " only " : "", M.ussd_allow, M.poll_s);
    register_indications();
    if (pthread_create(&M.th, NULL, modem_thread, NULL)) { LOGE("modem", "thread"); close(M.fd); M.fd = -1; M.st.up = false; }
    return 0;
}

static void modem_fini(void)
{
    if (M.fd < 0) return;
    for (int i = 0; i < M.ncalls; i++)       /* never leave a call of ours up when the runner goes away */
        if (M.calls && M.calls_now[i].state != MC_END && M.calls_now[i].dir == 1) {
            uint8_t t[8], r[64], id = M.calls_now[i].id;
            LOGI("modem", "exit: ending call %u", id);
            qsend(SVC_VOICE, 0x21, t, qmi_put_tlv(t, 0x01, &id, 1), NULL);
            (void)r;
        }
    M.stop = true;
    pthread_join(M.th, NULL);
    char b[512];
    int k = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(ind_count) && ind_count[i].n; i++)
        k += snprintf(b + k, sizeof b - k, " %02x/%04x x%u", ind_count[i].svc, ind_count[i].msg, ind_count[i].n);
    LOGI("modem", "indications received (svc/msg):%s", k ? b : " none");
    close(M.fd);
    M.fd = -1;
}

EL71_DEVICE(modem, .init = modem_init, .fini = modem_fini, .prio = 160);
