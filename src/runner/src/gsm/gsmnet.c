/* SPDX-License-Identifier: GPL-2.0-or-later */
/* gsm/gsmnet.c — EL71_GSM=hle: the L3 network side (gsmnet's vnet.inc: LU, CM service, CC, SMS relay, USSD) and its
 * bridge to the Nokia modem; no DSP cell, no LAPDm, no TDMA frames.  gsmrr.c (the host RR at the RR
 * SAP) feeds EL71's uplink L3 messages in (gsmnet_l3_up) and drains the downlink queues (gsmnet_take_dl).
 * The modem bridge (calls, SMS, USSD, '+'/0x91 numbers) came from the old virtual cell's vdsp.c, removed 2026-12-11.
 * Test knobs (PC): EL71_GSM_LOOP=1 (no modem: loop far end), EL71_GSM_MT=S (it calls EL71 after S s),
 * EL71_GSM_USSD_MT=S (a network-initiated USSD menu), EL71_GSM_STALL_MS (stall thread F at CONNECT). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "log.h"
#include "mem.h"
#include "timers.h"
#include "modem.h"
#include "simcard.h"
#include "gsmhle.h"


/* ---- constants vnet.inc needs (GSM 04.06 / 04.08, values as qemu hw/gsm) ---- */
#define GSM48_PD_RR 0x06
#define GSM48_PD_MM 0x05
#define GSM48_MT_RR_CHANNEL_RELEASE 0x0D
#define GSM48_MT_RR_PAGING_REQUEST_1 0x21
#define GSM48_RR_CAUSE_NORMAL 0x00
#define GSM48_LAI_BYTES 5
#define LAPDM_CONTROL_PF 0x10
#define LAPDM_CONTROL_RR 0x01
#define LAPDM_CONTROL_SABM 0x2F
#define LAPDM_CONTROL_UA 0x63
#define LAPDM_CONTROL_DISC 0x43
#define LAPDM_CONTROL_UI 0x03
#define LAPDM_SDCCH_INFO_BYTES 20
#define LAPDM_N200 8
#define GSM_MACBLOCK_PADDING 0x2B
#define GSM_XCCH_BLOCK_BYTES 23

static struct {
    unsigned mcc, mnc, mnc_len, lac;
    char name_long[33], name_short[17];
    bool name_fixed, plmn_fixed;
    bool loop;                  /* EL71_GSM_LOOP=1: no modem, the network answers every call itself (PC tests) */
    uint64_t loop_alert, loop_conn;
    void *shm;
} V = { .mcc = 999, .mnc = 99, .mnc_len = 2, .lac = 1 };

static void gsm_bts_encode_lai(uint8_t lai[5])
{
    unsigned m1 = V.mcc / 100 % 10, m2 = V.mcc / 10 % 10, m3 = V.mcc % 10;
    unsigned n1, n2, n3;
    if (V.mnc_len == 3) { n1 = V.mnc / 100 % 10; n2 = V.mnc / 10 % 10; n3 = V.mnc % 10; }
    else { n1 = V.mnc / 10 % 10; n2 = V.mnc % 10; n3 = 0xF; }
    lai[0] = (uint8_t)(m2 << 4 | m1);
    lai[1] = (uint8_t)(n3 << 4 | m3);
    lai[2] = (uint8_t)(n2 << 4 | n1);
    lai[3] = (uint8_t)(V.lac >> 8);
    lai[4] = (uint8_t)V.lac;
}

static void vn_mm_info_any(void *n);      /* vnet.inc's LU accept calls vn_mm_info(n) */
#define vn_mm_info(n) vn_mm_info_any(n)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"   /* TCH parts of vnet.inc: not wired yet */
#include "vnet.inc"
#pragma GCC diagnostic pop
#undef vn_mm_info

static VNet net;

/* GSM 7-bit packing (ASCII subset) for MM INFORMATION network names */
static size_t pack7(const char *s, uint8_t *out, unsigned *spare)
{
    size_t n = strlen(s), bits = 0, o = 0;
    memset(out, 0, 32);
    for (size_t i = 0; i < n && i < 32; i++) {
        uint8_t c = (uint8_t)s[i] & 0x7F;
        if (c == '@') c = 0;
        out[bits / 8] |= (uint8_t)(c << (bits % 8));
        if (bits % 8 > 1) out[bits / 8 + 1] |= (uint8_t)(c >> (8 - bits % 8));
        bits += 7;
    }
    o = (bits + 7) / 8;
    *spare = (unsigned)(o * 8 - bits);
    return o;
}
static void vn_mm_info_any(void *np)
{
    VNet *n = np;
    uint8_t m[80], p[32];
    size_t o = 0, k;
    unsigned sp;
    m[o++] = GSM48_PD_MM;
    m[o++] = 0x32;                                  /* MM INFORMATION */
    const char *full = V.name_long[0] ? V.name_long : "EL71 cell", *sh = V.name_short[0] ? V.name_short : full;
    k = pack7(full, p, &sp);
    m[o++] = 0x43; m[o++] = (uint8_t)(1 + k); m[o++] = (uint8_t)(0x80 | sp); memcpy(&m[o], p, k); o += k;
    k = pack7(sh, p, &sp);
    m[o++] = 0x45; m[o++] = (uint8_t)(1 + k); m[o++] = (uint8_t)(0x80 | sp); memcpy(&m[o], p, k); o += k;
    vn_queue(n, 0, m, o);
}


/* ---- the modem bridge: VnBox <-> modem.h (moved here from the removed vdsp.c, 2026-12-11) ---- */
/* the modem's remote party number (ASCII, '+' = international) -> VnbCc num: '+' and the digits 0-9 * # kept
 * (others dropped), at most VNB_NUM_DIGITS digits; returns the length */
unsigned gsmnet_number_for_cell(const char *in, char *out)
{
    unsigned o = 0, nd = 0;
    if (*in == '+') out[o++] = *in++;
    for (; *in && nd < VNB_NUM_DIGITS; in++)
        if ((*in >= '0' && *in <= '9') || *in == '*' || *in == '#') { out[o++] = *in; nd++; }
    return nd ? o : 0;
}
#include <pthread.h>
#define MTQ_N 16
static struct { uint8_t tpdu[VN_SMS_MAX]; uint8_t len; uint32_t tid; bool ack; } mtq[MTQ_N];
static unsigned mtq_h, mtq_n;
static struct { bool active, ack; uint32_t tid; uint64_t t0; } mt_out;
static struct { volatile bool busy, done; int rc; unsigned cause, mr, len; uint8_t pdu[260]; uint64_t t_loop; } mo;

static void mt_enqueue(const uint8_t *tpdu, unsigned len, uint32_t tid, bool ack)
{
    if (len > VN_SMS_MAX || mtq_n == MTQ_N) {
        LOGW("gsmnet", "incoming SMS dropped (%s): not acknowledged, the network will retry", len > VN_SMS_MAX ? "too long" : "queue full");
        if (ack) modem_sms_ack(tid, false, 22);
        return;
    }
    unsigned i = (mtq_h + mtq_n++) % MTQ_N;
    memcpy(mtq[i].tpdu, tpdu, len);
    mtq[i].len = (uint8_t)len;
    mtq[i].tid = tid;
    mtq[i].ack = ack;
    LOGI("gsmnet", "incoming SMS (%u bytes, %u queued) for EL71", len, mtq_n);
}

static void *mo_worker(void *arg)
{
    unsigned mr = 0, cause = 0;
    mo.rc = modem_sms_send_ex(mo.pdu, mo.len, &mr, &cause);
    mo.cause = mo.rc == 0 ? 0 : mo.rc == -1 ? 38 : cause;   /* refused locally (no sms permission / not allowed): network out of order */
    mo.mr = mr;
    __atomic_store_n(&mo.done, true, __ATOMIC_RELEASE);
    return NULL;
}

static void sms_poll(VnBox *b, bool modem_up)
{
    uint64_t now = host_now_ns();
    /* MO */
    if (b->mo_seq != b->mo_ack && !mo.busy) {
        mo.pdu[0] = 0;                               /* SMSC: the real SIM's own */
        memcpy(mo.pdu + 1, b->mo, b->mo_len);
        mo.len = 1u + b->mo_len;
        b->mo_ack = b->mo_seq;
        mo.busy = true;
        mo.done = false;
        LOGI("gsmnet", "EL71 sends an SMS (%u bytes TPDU)", b->mo_len);
        if (V.loop && !modem_up) {
            mo.t_loop = now + 1000000000ull;
        } else {
            pthread_t th;
            if (pthread_create(&th, NULL, mo_worker, NULL) == 0) pthread_detach(th);
            else { mo.rc = -1; mo.cause = 41; mo.done = true; }
        }
    }
    if (mo.busy && V.loop && !modem_up && mo.t_loop && now >= mo.t_loop) {
        mo.t_loop = 0;
        mo.rc = 0; mo.cause = 0;
        mo.done = true;
        mt_enqueue(mo.pdu + 1, mo.len - 1, 0, false);    /* SUBMIT: vnet turns it into a DELIVER from its DA */
    }
    if (mo.busy && __atomic_load_n(&mo.done, __ATOMIC_ACQUIRE)) {
        mo.busy = false;
        LOGI("gsmnet", "SMS from EL71: %s (cause %u) -> %s", mo.rc == 0 ? "sent" : "NOT sent", mo.cause,
             mo.rc == 0 ? "RP-ACK" : "RP-ERROR");
        vn_mo_result(&net, mo.rc == 0, (uint8_t)mo.cause);
    }
    /* MT: one at a time into vnet */
    if (!mt_out.active && mtq_n && b->mt_seq == b->mt_ack && !net.sms_pending) {
        unsigned i = mtq_h;
        mtq_h = (mtq_h + 1) % MTQ_N; mtq_n--;
        memcpy(b->mt, mtq[i].tpdu, mtq[i].len);
        b->mt_len = mtq[i].len;
        b->mt_oa[0] = 0xFF;                          /* SUBMIT -> DELIVER from its DA; DELIVER passed as is */
        b->mt_state = VNB_MT_NONE;
        b->mt_seq++;
        mt_out.active = true;
        mt_out.ack = mtq[i].ack;
        mt_out.tid = mtq[i].tid;
        mt_out.t0 = now;
        LOGI("gsmnet", "incoming SMS -> paging EL71");
    }
    if (mt_out.active && b->mt_seq == b->mt_ack && (b->mt_state == VNB_MT_DELIVERED || b->mt_state == VNB_MT_FAILED)) {
        bool ok = b->mt_state == VNB_MT_DELIVERED;
        LOGI("gsmnet", "incoming SMS %s EL71 (%.1f s)", ok ? "delivered to" : "NOT delivered to", (now - mt_out.t0) / 1e9);
        if (mt_out.ack) modem_sms_ack(mt_out.tid, ok, 111);
        b->mt_state = VNB_MT_NONE;
        mt_out.active = false;
    }
}

/* ---- USSD between EL71 and the modem ----
 * vnet.inc puts EL71's request / menu answer / cancel into uq; the modem's turns (ME_USSD) go into ua (UCS2 BE),
 * one at a time (a small queue while vnet has not taken the last one).
 * loop mode (PC): a pretend network — "*121#" opens a menu ("1" balance -> final answer, "2" a Cyrillic info text
 * as a second menu, "0" ends), any other code gets a final echo; EL71_GSM_USSD_MT=S: a network-initiated menu
 * S seconds after start. */
#define UAQ_N 4
static struct { uint8_t kind; uint16_t len; uint8_t a[VNB_USSD_A]; } uaq[UAQ_N];
static unsigned uaq_h, uaq_n;
static struct { int step; uint64_t at; uint8_t kind; char text[200]; } uloop;

static void ua_push_utf16(uint8_t kind, const uint16_t *t, unsigned nc)
{
    if (uaq_n == UAQ_N) { LOGW("gsmnet", "USSD: queue full, dropped"); return; }
    unsigned i = (uaq_h + uaq_n++) % UAQ_N;
    if (nc > VNB_USSD_A / 2) nc = VNB_USSD_A / 2;
    for (unsigned c = 0; c < nc; c++) { uaq[i].a[2 * c] = (uint8_t)(t[c] >> 8); uaq[i].a[2 * c + 1] = (uint8_t)t[c]; }
    uaq[i].len = (uint16_t)(nc * 2);
    uaq[i].kind = kind;
}

static void ua_push_utf8(uint8_t kind, const char *s)
{
    uint16_t t[182];
    unsigned k = 0;
    for (const unsigned char *p = (const unsigned char *)s; *p && k < 182;) {
        if (*p < 0x80) t[k++] = *p++;
        else if ((*p & 0xE0) == 0xC0 && p[1]) { t[k++] = (uint16_t)((p[0] & 0x1F) << 6 | (p[1] & 0x3F)); p += 2; }
        else if ((*p & 0xF0) == 0xE0 && p[1] && p[2]) { t[k++] = (uint16_t)((p[0] & 0x0F) << 12 | (p[1] & 0x3F) << 6 | (p[2] & 0x3F)); p += 3; }
        else p++;
    }
    ua_push_utf16(kind, t, k);
}

/* the pretend network of loop mode */
static void ussd_loop(uint8_t kind, const char *s)
{
    uint64_t now = host_now_ns();
    uloop.at = now + 1500000000ull;
    if (kind == VNB_UQ_CANCEL) { uloop.step = 0; uloop.at = 0; LOGI("gsmnet", "loop USSD: cancelled by EL71"); return; }
    if (kind == VNB_UQ_REQ && !strcmp(s, "*121#")) {
        uloop.step = 1; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "Test menu:\n1 Balance\n2 Info\n0 Exit");
    } else if (kind == VNB_UQ_REQ && !strcmp(s, "*122#")) {    /* a one-frame menu (LAPDm test) */
        uloop.step = 1; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "M");
    } else if (kind == VNB_UQ_REQ) {
        uloop.step = 0; uloop.kind = VNB_UA_FINAL;
        snprintf(uloop.text, sizeof uloop.text, "Request %.40s accepted. Test balance 12.34 UAH, valid to 31.12.2026", s);
    } else if (!strcmp(s, "1")) {
        uloop.step = 0; uloop.kind = VNB_UA_FINAL;
        snprintf(uloop.text, sizeof uloop.text, "Balance: 12.34 UAH");
    } else if (!strcmp(s, "2")) {
        uloop.step = 2; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "Тест: інформація про тариф.\n0 Назад");
    } else if (!strcmp(s, "0") && uloop.step == 2) {
        uloop.step = 1; uloop.kind = VNB_UA_MENU;
        snprintf(uloop.text, sizeof uloop.text, "Test menu:\n1 Balance\n2 Info\n0 Exit");
    } else {
        uloop.step = 0; uloop.kind = VNB_UA_END; uloop.text[0] = 0;
    }
    LOGI("gsmnet", "loop USSD: %s '%s' -> kind %u in 1.5 s", kind == VNB_UQ_REQ ? "request" : "answer", s, uloop.kind);
}

static void ussd_poll(VnBox *b, bool loop)
{
    if (b->uq_seq != b->uq_ack) {
        char s[VNB_USSD_Q + 1];
        unsigned n = b->uq_len <= VNB_USSD_Q ? b->uq_len : VNB_USSD_Q;
        memcpy(s, b->uq, n);
        s[n] = 0;
        uint8_t kind = b->uq_kind;
        b->uq_ack = b->uq_seq;
        LOGI("gsmnet", "EL71 USSD %s (%u characters)", kind == VNB_UQ_REQ ? "request" : kind == VNB_UQ_REPLY ? "menu answer" : "cancel", n);
        if (loop) {
            ussd_loop(kind, s);
        } else {
            int rc = kind == VNB_UQ_REQ ? modem_ussd_orig(s, n) : kind == VNB_UQ_REPLY ? modem_ussd_answer(s, n) : modem_ussd_cancel();
            if (rc && kind != VNB_UQ_CANCEL) {
                static const uint16_t none[1];
                ua_push_utf16(VNB_UA_END, none, 0);        /* not sent: EL71 shows the request failed */
            }
        }
    }
    if (loop) {
        uint64_t now = host_now_ns();
        static uint64_t mt_at;
        if (!mt_at && getenv("EL71_GSM_USSD_MT")) mt_at = now + (uint64_t)atoi(getenv("EL71_GSM_USSD_MT")) * 1000000000ull;
        if (mt_at > 1 && now >= mt_at) {
            mt_at = 1;
            uloop.step = 1;
            LOGI("gsmnet", "loop USSD: network-initiated menu");
            ua_push_utf8(VNB_UA_MENU, "Network message:\n1 Balance\n0 Exit");
        }
        if (uloop.at && now >= uloop.at) { uloop.at = 0; ua_push_utf8(uloop.kind, uloop.text); }
    }
    if (uaq_n && b->ua_seq == b->ua_ack) {
        unsigned i = uaq_h;
        uaq_h = (uaq_h + 1) % UAQ_N; uaq_n--;
        memcpy(b->ua, uaq[i].a, uaq[i].len);
        b->ua_len = uaq[i].len;
        b->ua_kind = uaq[i].kind;
        b->ua_seq = (uint8_t)(b->ua_seq + 1);
        LOGI("gsmnet", "USSD to EL71: %s, %u characters", uaq[i].kind == VNB_UA_FINAL ? "answer" : uaq[i].kind == VNB_UA_MENU ?
             "menu" : uaq[i].kind == VNB_UA_NOTIFY ? "notification" : "end", uaq[i].len / 2u);
    }
}


/* ---- the modem bridge: VnBox <-> modem.h ---- */
/* the modem's remote party number (ASCII, '+' = international) -> VnbCc num: '+' and the digits 0-9 * # kept
 * (others dropped), at most VNB_NUM_DIGITS digits; returns the length */
static struct { int state; uint8_t id; bool active; bool alerted, connected; } call;

/* the cell's trace ring (vnet.inc vn_trace: 'U' L3 from EL71, 'D' L3 to it, 'R' RACH, 'A' TCH, 'E' channel end) */
static void trace_drain(void)
{
    static uint8_t r;
    VnBox *b = &net.box;
    if ((uint8_t)(b->tr_w - r) > VNB_TR_N) r = (uint8_t)(b->tr_w - VNB_TR_N);
    while (r != b->tr_w) {
        char hex[64] = "";
        unsigned k = b->tr[r % VNB_TR_N].len;
        for (unsigned i = 0; i < k && i < 14; i++) snprintf(hex + 3 * i, 4, " %02x", b->tr[r % VNB_TR_N].d[i]);
        LOGI("gsmnet", "cell %c%s", b->tr[r % VNB_TR_N].kind, hex);
        r++;
    }
}

void gsmnet_bridge_poll(void)
{
    VnBox *b = &net.box;
    trace_drain();
    modem_status_t st;
    modem_get_status(&st);
    b->bridge = st.up ? 1 : 0;
    /* the signal bars: gsmrr.c (filtered, gsmrr_sig_step) */
    if (V.loop && !st.up) {              /* test far end: rings after 2 s, answers after 4 s */
        uint64_t now = host_now_ns();
        b->bridge = 1;
        while (b->up_r != b->up_w) {
            VnbCc e = b->up[b->up_r % VNB_CC_N];
            b->up_r = (uint8_t)(b->up_r + 1);
            LOGI("gsmnet", "loop far end: event %u from EL71%s", e.ev, e.ev == VNB_CC_DTMF_START ? " (DTMF start)" :
                 e.ev == VNB_CC_DTMF_STOP ? " (DTMF stop)" : e.ev == VNB_CC_HOLD ? " (hold)" : e.ev == VNB_CC_RETRIEVE ? " (retrieve)" : "");
            if (e.ev == VNB_CC_SETUP) { V.loop_alert = now + 2000000000ull; V.loop_conn = now + 4000000000ull; }
            if (e.ev == VNB_CC_DISC) V.loop_alert = V.loop_conn = 0;
        }
        static uint64_t mt_at;          /* test knob EL71_GSM_MT=S: the far end calls EL71 S seconds after start */
        if (!mt_at && getenv("EL71_GSM_MT")) mt_at = now + (uint64_t)atoi(getenv("EL71_GSM_MT")) * 1000000000ull;
        if (mt_at > 1 && now >= mt_at && (uint8_t)(b->dn_w - b->dn_r) < VNB_CC_N) {
            VnbCc m = { .ev = VNB_CC_SETUP, .len = 10 };
            memcpy(m.num, "0123456789", 10);
            b->dn[b->dn_w % VNB_CC_N] = m; b->dn_w = (uint8_t)(b->dn_w + 1);
            mt_at = 1;
            LOGI("gsmnet", "loop far end: calling EL71");
        }
        VnbCc d = { 0 };
        if (V.loop_alert && now >= V.loop_alert) { d.ev = VNB_CC_ALERT; V.loop_alert = 0; }
        else if (V.loop_conn && now >= V.loop_conn) { d.ev = VNB_CC_CONNECT; V.loop_conn = 0; }
        if (d.ev) { b->dn[b->dn_w % VNB_CC_N] = d; b->dn_w = (uint8_t)(b->dn_w + 1); LOGI("gsmnet", "loop far end: event %u to EL71", d.ev); }
        if (d.ev == VNB_CC_CONNECT && getenv("EL71_GSM_STALL_MS")) {   /* test knob: a host stall of thread F (phone) */
            long ms = atol(getenv("EL71_GSM_STALL_MS"));
            struct timespec ts = { ms / 1000, (ms % 1000) * 1000000L };
            LOGI("gsmnet", "test: stalling thread F %ld ms", ms);
            nanosleep(&ts, NULL);
        }
        sms_poll(b, false);
        ussd_poll(b, true);
        return;
    }
    if (st.up && !V.plmn_fixed && st.mcc && st.mcc < 1000 && (st.mcc != V.mcc || st.mnc != V.mnc)) {
        V.mcc = st.mcc; V.mnc = st.mnc; V.mnc_len = st.mnc_len ? st.mnc_len : 2;   /* the cell = the real network */
        LOGI("gsmnet", "cell PLMN follows the Nokia's network: %03u-%0*u", V.mcc, V.mnc_len, V.mnc);
    }
    if (st.up && !V.name_fixed && (st.long_name[0] || st.spn[0])) {   /* follows SIM swap / roaming; sent at every LU */
        snprintf(V.name_long, sizeof V.name_long, "%s", st.spn[0] ? st.spn : st.long_name);   /* the Nokia shows the SPN */
        snprintf(V.name_short, sizeof V.name_short, "%s", V.name_long);
    }
    /* cell -> far end */
    while (b->up_r != b->up_w) {
        VnbCc e = b->up[b->up_r % VNB_CC_N];
        b->up_r = (uint8_t)(b->up_r + 1);
        if (e.ev == VNB_CC_SETUP) {
            char num[VNB_NUM_MAX + 1];             /* '+' kept: the modem dials it as international */
            unsigned l = e.len < VNB_NUM_MAX ? e.len : VNB_NUM_MAX;
            memcpy(num, e.num, l); num[l] = 0;
            uint8_t id = 0;
            char m[32];
            LOGI("gsmnet", "EL71 dials %s", simcard_mask(num, m, sizeof m));
            if (modem_dial(num, &id) == 0) { call.active = true; call.id = id; call.alerted = call.connected = false; }
            else {
                VnbCc d = { .ev = VNB_CC_DISC, .cause = 34 };   /* no circuit (modem refused or calls not allowed) */
                b->dn[b->dn_w % VNB_CC_N] = d; b->dn_w = (uint8_t)(b->dn_w + 1);
            }
        } else if (e.ev == VNB_CC_HOLD || e.ev == VNB_CC_RETRIEVE) {
            LOGI("gsmnet", "EL71 %s the call", e.ev == VNB_CC_HOLD ? "holds" : "retrieves");
            if (call.active && call.connected) modem_hold(e.ev == VNB_CC_HOLD);
        } else if (e.ev == VNB_CC_DTMF_START || e.ev == VNB_CC_DTMF_STOP) {
            static char digit;
            if (e.ev == VNB_CC_DTMF_START) digit = e.num[0];
            LOGI("gsmnet", "EL71 DTMF %s", e.ev == VNB_CC_DTMF_START ? "start" : "stop");   /* the digit is not logged */
            if (call.active && call.connected) modem_dtmf(call.id, digit, e.ev == VNB_CC_DTMF_START);
        } else if (e.ev == VNB_CC_DISC) {
            LOGI("gsmnet", "EL71 hangs up (cause %u)", e.cause);
            if (call.active) modem_hangup(call.id);
            call.active = false;
        } else if (e.ev == VNB_CC_CONNECT) {
            LOGI("gsmnet", "EL71 answers the incoming call");
            if (call.active) modem_answer(call.id);   /* refused by modem.c unless --modem ...,answer */
        }
    }
    /* far end -> cell */
    modem_event_t me;
    while (modem_poll_event(&me)) {
        if (me.kind == ME_CALLS) {
            const modem_call_t *c = NULL;
            for (int i = 0; i < me.ncalls; i++)
                if ((call.active && me.calls[i].id == call.id) || (!call.active && me.calls[i].state == MC_INCOMING)) c = &me.calls[i];
            VnbCc d = { 0 };
            if (!c && call.active) { d.ev = VNB_CC_DISC; d.cause = 16; call.active = false; }
            else if (c && !call.active && c->state == MC_INCOMING) {
                call.active = true; call.id = c->id; call.alerted = call.connected = false;
                d.ev = VNB_CC_SETUP;
                d.len = (uint8_t)gsmnet_number_for_cell(c->number, d.num);   /* '+' kept: EL71 gets TON 0x91 */
            } else if (c && (c->state == MC_ALERTING) && !call.alerted) {
                d.ev = VNB_CC_ALERT; call.alerted = true;
                d.cause = c->alerting == 2 ? 1 : 0;      /* remote alerting: in-band ring-back / announcement */
                LOGI("gsmnet", "far end alerting (%s)", c->alerting == 2 ? "remote: the network's ring-back or "
                     "announcement in band, EL71 told so (progress indicator 8)" : c->alerting == 1 ?
                     "local: EL71 plays its own ring-back" : "type not given: EL71 plays its own ring-back");
            }
            else if (c && c->state == MC_CONVERSATION && !call.connected) { d.ev = VNB_CC_CONNECT; call.connected = true; }
            else if (c && (c->state == MC_END || c->state == MC_DISCONNECTING)) {
                const char *nm = "";
                d.ev = VNB_CC_DISC;
                d.cause = (uint8_t)(c->end_reason ? qmi_end_reason_cause(c->end_reason, &nm) : 16);
                call.active = false;
                LOGI("gsmnet", "far end released the call: CC cause %u to EL71", d.cause);
            }
            if (d.ev && (uint8_t)(b->dn_w - b->dn_r) < VNB_CC_N) { b->dn[b->dn_w % VNB_CC_N] = d; b->dn_w = (uint8_t)(b->dn_w + 1); }
        } else if (me.kind == ME_SMS && me.pdu_len > 1) {
            /* transfer route = bare TPDU, RAW_READ = SMSC + TPDU; check the shape to be sure */
            unsigned sl = me.pdu[0] + 1u < me.pdu_len ? me.pdu[0] + 1u : 0;
            if (sms_tpdu_is_deliver(me.pdu, me.pdu_len)) sl = 0;
            else if (sl && sms_tpdu_is_deliver(me.pdu + sl, me.pdu_len - sl)) ;
            else sl = me.sms_smsc ? sl : 0;
            mt_enqueue(me.pdu + sl, me.pdu_len - sl, me.sms_tid, me.sms_ack_needed);
        } else if (me.kind == ME_USSD) {
            ua_push_utf16(me.ussd_kind, me.ussd, me.ussd_len);
        }
    }
    sms_poll(b, st.up);
    ussd_poll(b, false);
}

/* ---- interface for gsmrr.c (the host RR) ---- */
static unsigned polls;

void gsmnet_init(unsigned mcc, unsigned mnc, unsigned mnc_len)
{
    V.mcc = mcc; V.mnc = mnc; V.mnc_len = mnc_len;
    V.loop = getenv("EL71_GSM_LOOP") && atoi(getenv("EL71_GSM_LOOP"));
    memset(&net, 0, sizeof net);
    vn_link_reset(&net.l[0], 0);
    vn_link_reset(&net.l[1], 3);
    LOGI("gsmnet", "L3 network for EL71_GSM=hle: %03u-%0*u LAC %u%s", mcc, (int)mnc_len, mnc, V.lac,
         V.loop ? ", loop (no modem: answers calls itself, echoes SMS, pretend USSD)" : "");
}

/* EL71 opened a dedicated connection (RR_EST_REQ): a fresh channel, then its initial message */
void gsmnet_channel_start(void) { vn_channel_start(&net); }
void gsmnet_channel_end(void) { vn_channel_end(&net); }
void gsmnet_tch_start(void) { vn_tch_start(&net); }
bool gsmnet_active(void) { return net.active; }
bool gsmnet_in_call(void) { return net.active && net.tch; }

/* an uplink L3 message of EL71 (SAPI 0 or 3) */
void gsmnet_l3_up(unsigned sapi, const uint8_t *m, unsigned len)
{
    if (!net.active) vn_channel_start(&net);
    vn_l3(&net, sapi == 3 ? 1 : 0, m, len);
    trace_drain();
}

/* next downlink L3 message (*sapi 0 / 3); false = none */
bool gsmnet_take_dl(uint8_t *m, unsigned *len, unsigned *sapi)
{
    if (net.active && net.release_req && net.l[1].qn == 0 && net.l[0].qn == 0)
        vn_release_now(&net);                      /* CHANNEL RELEASE once everything else went out (vn_sdcch_tx) */
    for (int s = 0; s < 2; s++) {
        VnLink *l = &net.l[s];
        if (!l->qn) continue;
        VnMsg *q = &l->q[l->qh];
        memcpy(m, q->data, q->len);
        *len = q->len;
        *sapi = s ? 3 : 0;
        l->qh = (uint8_t)((l->qh + 1) % VN_QUEUE);
        l->qn--;
        return true;
    }
    return false;
}

/* paging wanted (MT call / SMS / USSD): returns true once per paging start */
bool gsmnet_paging(void)
{
    static bool was;
    bool p = net.page_left && !net.active;
    if (p && !was) { was = true; return true; }
    if (!p) was = false;
    if (net.page_left) net.page_left = net.page_left > 3 ? net.page_left - 3 : 0;   /* ~3 paging blocks per vn_poll */
    return false;
}

/* ~13 times a second (thread F) */
void gsmnet_poll(void)
{
    polls++;
    if (net.l[1].send_sabm) {                     /* SAPI 3 set up by the network (MT SMS): no LAPDm here, the */
        net.l[1].send_sabm = false;               /* host RR tells SMS_L2IF (gsmrr.c sapi3_up), the link is up */
        net.l[1].est = true;
        if (net.mode == VN_MT) vn_deliver(&net);
    }
    if (net.tch) net.tch_ul = net.clk;            /* no TCH blocks in this mode: the phone is on the TCH until released */
    vn_poll(&net);
    gsmnet_bridge_poll();
    trace_drain();
}

/* EL71's IMSI as mobile identity LV (from its location update), for the PAGING RESPONSE the host RR builds */
bool gsmnet_mi(uint8_t mi[9])
{
    if (!net.mi[0]) return false;
    memcpy(mi, net.mi, 1 + net.mi[0]);
    return true;
}
