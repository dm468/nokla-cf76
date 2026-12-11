/* vnet.inc - copied from gsmnet/dspfake/src/vnet.c (GPL-2.0-or-later, ran on a real EL71 2026-11-21/22) and included
 * by gsm/gsmnet.c (until 2026-12-11 by vdsp.c).  Changes: MM INFORMATION from the operator name (vn_mm_info) instead of "Virtual Network";
 * the type of number of the called/calling party BCD numbers is kept ('+' <-> 0x91, vn_bcd_number_*), up to 20
 * digits; ALERTING carries progress indicator #8 when the far end's network gives the ring-back in band.
 * Original comment:
 * vnet.c - the dedicated side of the virtual cell (included by vcell.c after bts_qemu.c): LAPDm on SDCCH/4 sub 0
 * with SAPI 0 (RR/MM) and SAPI 3 (SMS). MM: LOCATION UPDATING -> accept + MM INFORMATION (name "Virtual Network"),
 * CM SERVICE REQUEST (SMS, call, USSD) -> accept. No authentication, no ciphering, no TMSI. One phone, one
 * transaction. Everything beyond the radio is the relay on the PC, reached through the bridge mailbox VnBox
 * (address in shm DB76/DB77, magic "VNB1"; vnlink over bt-pan): no bridge = the cell is off the air (vcell.c).
 * SMS: an SMS-SUBMIT goes to the bridge (mo_*; RP-ERROR 42 if the previous one was not taken yet, 38 without a
 * bridge); the bridge's mt_* = an SMS-DELIVER built by the relay (its time stamp; passed through as is) or an
 * SMS-SUBMIT with the sender's address (converted here) -> paging, SAPI 3, CP-DATA/RP-DATA.
 * Calls: CC (PD 3 on SAPI 0) MO SETUP -> CALL PROCEEDING + ASSIGNMENT to TCH/F, the far end = the relay (VnBox
 * up/dn event rings; no bridge = RELEASE COMPLETE 38); MT: paging, SETUP (calling number), CALL CONFIRMED /
 * ALERTING / CONNECT -> CONNECT ACK; DISCONNECT / RELEASE / RELEASE COMPLETE both ways. Speech: vcell.c.
 * USSD: forwarded to the relay, its answer returned (vn_l3_ss). */

#define VN_L3_MAX 251
#define VN_QUEUE 4
#define VN_IDLE_END 12      /* SDCCH blocks with nothing to say after CHANNEL RELEASE -> channel considered free */
#define VN_PAGE_BLOCKS 300  /* CCCH blocks carrying the paging (3 per 51-multiframe: ~70 s) */
#define VN_SMS_MAX 176
#define VN_HZ 13            /* vn_poll calls per second (3 CCCH blocks per 51-multiframe) */
#define VN_CALL_PAGE 120    /* CCCH blocks of paging for an MT call (~28 s) */

typedef struct {
    uint8_t data[VN_L3_MAX];
    uint16_t len;
} VnMsg;

typedef struct {
    uint8_t sapi;
    bool est, send_ua, disc, send_sabm, send_rr, unack;
    uint8_t vs, vr, retx;
    uint16_t sent_off, sent_len;
    VnMsg ua_info;
    VnMsg q[VN_QUEUE];
    uint8_t qh, qn;
    VnMsg rx;
} VnLink;

enum { VN_IDLE, VN_LU, VN_MO, VN_MT, VN_CALL, VN_SS };

/* call states (network side) */
enum { CC_NULL, CC_MO_PROC, CC_MO_DELIV, CC_MO_CONN, CC_ACTIVE, CC_MT_PAGE, CC_MT_PRES, CC_MT_CONF, CC_MT_RING,
       CC_DISC, CC_REL };
/* guard timer events */
enum { CT_NONE, CT_GUARD };

#include "vnbox.h"

typedef struct {
    bool active, release;
    uint8_t mode, idle;
    VnLink l[2];               /* SAPI 0, SAPI 3 */
    uint8_t mi[9];             /* mobile identity (LV) of the phone, from LU / CM SERVICE REQUEST */
    uint8_t sms[VN_SMS_MAX];   /* SMS-DELIVER TPDU waiting for delivery */
    uint8_t sms_len;
    bool sms_pending, rp_acked, release_req;
    bool mo_wait;              /* (el71-native) SMS-SUBMIT handed to the bridge, RP-ACK/RP-ERROR waits for its result */
    uint8_t mo_mr, mo_back;    /* RP message reference, CP TI/PD octet for the answer */
    uint32_t mo_t;             /* clk when it went to the bridge */
    uint16_t page_left;
    bool mt_bridge;            /* the pending SMS came from the bridge */
    bool paging;               /* paging for the pending SMS started and not answered yet */
    uint16_t stats[8];         /* 0 L3 in, 1 L3 out, 2 SMS in, 3 SMS delivered, 4 pages, 5 bad frames, 6 calls */
    uint32_t clk;              /* vn_poll ticks (VN_HZ per second) */
    uint8_t cc;                /* CC_* */
    uint8_t cc_ti;             /* TI octet (high nibble) of our CC messages: the MS's TI with the flag flipped */
    bool cc_bridge;            /* the far end is the bridge (the relay) */
    bool cc_up_disc;           /* the far end knows the call is gone */
    uint8_t cc_tev;            /* CT_* at cc_t */
    uint32_t cc_t;
    uint8_t cc_nlen;
    char cc_num[VNB_NUM_MAX];  /* MO: called number, MT: calling number (['+'] digits, see vnbox.h) */
    bool tch;                  /* the phone is on our TCH/F (vcell.c makes the TCH bursts) */
    bool tch_go;               /* ASSIGNMENT COMMAND went out on the SDCCH: switch after that block */
    uint8_t facch_n;           /* FACCH blocks since the last LAPDm frame (pacing, see vn_facch_tx) */
    bool sp_on;                /* the speech ring has filled up once (jitter buffer), frames are being played */
    uint32_t tch_ul;           /* clk of the last uplink block on the TCH: L1 hands one over every block, fill
                                * frames too (emulator: 2450 in a row), so silence = the phone has left the TCH */
    bool off;                  /* no bridge for VCELL_OFF_FRAMES: the cell is not on the air (phone: no network) */
    uint16_t off_cnt;          /* frames without a bridge */
    uint8_t ss_st;             /* (el71-native) USSD session: SS_NONE / SS_NET (network's turn) / SS_MS (EL71's) */
    uint8_t ss_ti, ss_inv;     /* TI octet of our messages (flag set for an MO session), EL71's invoke id */
    uint8_t ss_myinv, ss_op;   /* our last invoke id and its operation (60 USSR, 61 USSN) */
    bool ss_mt, ss_page;       /* network-initiated session / its paging running */
    bool ss_last;              /* our last invoke was the network's final text (session already over there) */
    uint32_t ss_t;             /* clk of the last step (timeouts) */
    uint8_t ss_pkind;          /* network-initiated: VNB_UA_MENU/NOTIFY waiting for the paging response */
    uint16_t ss_plen;
    uint8_t ss_ptext[VNB_USSD_A];
    VnBox box;
} VNet;

enum { SS_NONE, SS_NET, SS_MS };
static void vn_uq(VNet *n, uint8_t kind, const char *s, size_t k);
static void vn_ss_mt_start(VNet *n);

static void vn_link_reset(VnLink *l, uint8_t sapi) {
    memset(l, 0, sizeof(*l));
    l->sapi = sapi;
}

/* SDCCH -> FACCH (assignment): a new link (the phone sends SABM), queued messages kept, the ASSIGNMENT COMMAND
 * itself (queue head, unacknowledged) dropped */
static void vn_link_move(VnLink *l) {
    VnMsg q[VN_QUEUE];
    uint8_t qh = l->qh, qn = l->qn, sapi = l->sapi, i;
    memcpy(q, l->q, sizeof(q));
    if (qn && q[qh].len >= 2 && q[qh].data[0] == GSM48_PD_RR && q[qh].data[1] == 0x2E) {
        qh = (qh + 1) % VN_QUEUE;
        qn--;
    }
    vn_link_reset(l, sapi);
    for (i = 0; i < qn; i++)
        l->q[i] = q[(qh + i) % VN_QUEUE];
    l->qn = qn;
}

static void vn_trace(VNet *n, uint8_t kind, const uint8_t *d, size_t len) {
    VnBox *b = &n->box;
    uint8_t w = b->tr_w;
    if (len > sizeof(b->tr[0].d))
        len = sizeof(b->tr[0].d);
    b->tr[w % VNB_TR_N].kind = kind;
    b->tr[w % VNB_TR_N].len = (uint8_t) len;
    if (len)
        memcpy(b->tr[w % VNB_TR_N].d, d, len);
    b->tr_w = (uint8_t) (w + 1);
}

/* (el71-native) the rest of a long message as '+' trace lines (SS messages: the whole Facility in the log) */
static void vn_trace_rest(VNet *n, const uint8_t *m, size_t len) {
    for (size_t o = 14; o < len; o += 14)
        vn_trace(n, '+', m + o, len - o < 14 ? len - o : 14);
}

static void vn_queue(VNet *n, int s, const uint8_t *m, size_t len) {
    VnLink *l = &n->l[s];
    if (l->qn == VN_QUEUE || len > VN_L3_MAX)
        return;
    vn_trace(n, 'D', m, len);
    VnMsg *q = &l->q[(l->qh + l->qn) % VN_QUEUE];
    memcpy(q->data, m, len);
    q->len = (uint16_t) len;
    l->qn++;
    n->stats[1]++;
}

/* CHANNEL RELEASE once SAPI 3 has sent everything (vn_sdcch_tx) */
static void vn_release(VNet *n) {
    n->release_req = true;
}

static void vn_release_now(VNet *n) {
    static const uint8_t rel[] = { GSM48_PD_RR, GSM48_MT_RR_CHANNEL_RELEASE, GSM48_RR_CAUSE_NORMAL };
    n->release_req = false;
    if (n->release)
        return;
    vn_queue(n, 0, rel, sizeof(rel));
    n->release = true;
    n->idle = 0;
}

static void vn_cc_lost(VNet *n);

static void vn_channel_end_why(VNet *n, uint8_t why);
static void vn_channel_end(VNet *n) {
    vn_channel_end_why(n, 0);
}

static void vn_channel_end_why(VNet *n, uint8_t why) {
    vn_trace(n, 'E', &why, 1);
    n->sp_on = false;
    n->box.sp_r = n->box.sp_w;  /* drop what is left of the far end's speech */
    vn_cc_lost(n);
    n->active = false;
    n->tch = false;
    n->tch_go = false;
    n->release = false;
    n->release_req = false;
    vn_link_reset(&n->l[0], 0);
    vn_link_reset(&n->l[1], 3);
    if (n->sms_pending && n->mode == VN_MO && n->mi[0]) {
        n->page_left = VN_PAGE_BLOCKS;
        n->paging = true;
    }
    n->mode = VN_IDLE;
}

/* RACH answered with an IMMEDIATE ASSIGNMENT: a fresh dedicated channel */
static void vn_channel_start(VNet *n) {
    if (n->active) {
        uint8_t why = 2;
        vn_trace(n, 'E', &why, 1);
    }
    vn_cc_lost(n);              /* a new access: whatever call the old channel had is gone (MT paging stays) */
    if (n->ss_st != SS_NONE) {  /* a USSD session of the old channel */
        vn_uq(n, VNB_UQ_CANCEL, 0, 0);
        n->ss_st = SS_NONE;
        n->ss_mt = false;
    }
    if (n->mo_wait)             /* an SMS whose result never came back to that channel */
        n->mo_wait = false;
    n->active = true;
    n->release = false;
    n->release_req = false;
    n->idle = 0;
    n->mode = VN_IDLE;
    n->rp_acked = false;
    n->page_left = 0;
    n->paging = false;
    n->tch = false;
    n->tch_go = false;
    vn_link_reset(&n->l[0], 0);
    vn_link_reset(&n->l[1], 3);
}

/* vcell.c: the phone has left the SDCCH for the TCH */
static void vn_tch_start(VNet *n) {
    vn_trace(n, 'A', 0, 0);
    n->tch = true;
    n->tch_go = false;
    n->facch_n = 0;
    n->tch_ul = n->clk;
    vn_link_move(&n->l[0]);
    vn_link_reset(&n->l[1], 3);
}

static void vn_save_mi(VNet *n, const uint8_t *lv, const uint8_t *end) {
    if (lv >= end || lv[0] == 0 || lv[0] > 8 || lv + 1 + lv[0] > end)
        return;
    if ((lv[1] & 7) != 1)      /* IMSI only (no TMSI is ever given out) */
        return;
    memcpy(n->mi, lv, 1 + lv[0]);
    memcpy(n->box.imsi, lv, 1 + lv[0]);
}

/* SMS-SUBMIT -> SMS-DELIVER (sender = oa, or the destination address when oa is 0; fixed time stamp); an
 * SMS-DELIVER (the relay's, with the PC's time) is taken as is;
 * 0 if not a SUBMIT */
static int vn_submit_to_deliver(VNet *n, const uint8_t *t, size_t len, const uint8_t *oa) {
    static const uint8_t scts[7] = { 0x62, 0x11, 0x12, 0x00, 0x00, 0x00, 0x00 };   /* 26-11-21 00:00:00 +0 */
    size_t i = 2, alen, vp = 0, o = 0;
    uint8_t *d = n->sms;

    if (len >= 7 && ((t[0] & 3) == 0 || (t[0] & 3) == 2) && len <= VN_SMS_MAX) {   /* SMS-DELIVER / STATUS-REPORT */
        memcpy(d, t, len);
        n->sms_len = (uint8_t) len;
        return 1;
    }
    if (len < 7 || (t[0] & 3) != 1)
        return 0;
    switch ((t[0] >> 3) & 3) {
        case 2: vp = 1; break;
        case 1: case 3: vp = 7; break;
    }
    alen = 2 + (t[i] + 1) / 2;          /* DA: digit count, TOA, BCD */
    if (i + alen + 2 + vp + 1 > len)
        return 0;
    d[o++] = 0x04 | (t[0] & 0x40);      /* SMS-DELIVER, no more messages, UDHI kept */
    if (oa && oa[0] <= 20) {
        size_t olen = 2 + (oa[0] + 1) / 2;
        memcpy(&d[o], oa, olen);
        o += olen;
    } else {
        memcpy(&d[o], &t[i], alen);     /* OA = DA */
        o += alen;
    }
    i += alen;
    d[o++] = t[i++];                    /* PID */
    d[o++] = t[i++];                    /* DCS */
    i += vp;
    memcpy(&d[o], scts, 7);
    o += 7;
    if (o + (len - i) > VN_SMS_MAX)
        return 0;
    memcpy(&d[o], &t[i], len - i);      /* UDL + UD */
    o += len - i;
    n->sms_len = (uint8_t) o;
    return 1;
}

static void vn_cp(VNet *n, uint8_t ti_pd, uint8_t type, const uint8_t *rp, size_t rplen) {
    uint8_t m[3 + VN_L3_MAX];
    m[0] = ti_pd;
    m[1] = type;
    if (type == 0x01) {
        m[2] = (uint8_t) rplen;
        memcpy(&m[3], rp, rplen);
        vn_queue(n, 1, m, 3 + rplen);
    } else {
        vn_queue(n, 1, m, 2);
    }
}

static void vn_deliver(VNet *n) {
    uint8_t rp[6 + VN_SMS_MAX];
    size_t o = 0;
    rp[o++] = 0x01;                     /* RP-DATA network -> MS */
    rp[o++] = 0x42;                     /* RP-MR */
    rp[o++] = 2; rp[o++] = 0x91; rp[o++] = 0x10;   /* RP-OA = service centre "01" */
    rp[o++] = 0;                        /* RP-DA */
    rp[o++] = n->sms_len;
    memcpy(&rp[o], n->sms, n->sms_len);
    o += n->sms_len;
    vn_cp(n, 0x09, 0x01, rp, o);        /* TI 0, network-originated */
}

/* (el71-native) the bridge's result for the SMS-SUBMIT waiting in mo_wait: RP-ACK, or RP-ERROR with an RP cause
 * (GSM 04.11 8.2.5.4: 41 temporary failure, 38 network out of order, 42 congestion, 21 short message rejected ...) */
static void vn_mo_result(VNet *n, bool ok, uint8_t cause) {
    if (!n->mo_wait)
        return;
    n->mo_wait = false;
    if (!n->active)
        return;                                         /* the channel is gone: EL71 will retry by itself */
    if (ok) {
        uint8_t ack[2] = { 0x03, n->mo_mr };            /* RP-ACK network -> MS */
        vn_cp(n, n->mo_back, 0x01, ack, sizeof(ack));
    } else {
        uint8_t err[4] = { 0x05, n->mo_mr, 1, (uint8_t) (cause & 0x7F) };   /* RP-ERROR network -> MS */
        vn_cp(n, n->mo_back, 0x01, err, sizeof(err));
    }
    n->rp_acked = true;
}

static void vn_cc_mt_setup(VNet *n);

/* MM INFORMATION: full + short network name (GSM 7-bit packed; octet 3 = ext, coding 0, spare bits) */
static const uint8_t VN_MM_INFO[] __attribute__((unused)) = { 0x05, 0x32, 0x43, 0x0F, 0x87, 0xD6, 0xB4, 0x9C, 0x5E, 0x0F, 0xB3, 0x41, 0xCE, 0x32, 0xFD, 0xFE, 0x96, 0xAF, 0x01, 0x45, 0x08, 0x87, 0xD6, 0xB4, 0x9C, 0x5E, 0x0F, 0xB3, 0x01 };

static void vn_l3_mm_rr(VNet *n, const uint8_t *m, size_t len) {
    const uint8_t *end = m + len;
    uint8_t pd = m[0] & 0x0F, mt = m[1] & 0x3F;

    if (pd == GSM48_PD_MM && mt == 0x08) {                  /* LOCATION UPDATING REQUEST */
        uint8_t acc[2 + GSM48_LAI_BYTES] = { GSM48_PD_MM, 0x02 };
        if (len > 9)
            vn_save_mi(n, &m[9], end);
        gsm_bts_encode_lai(&acc[2]);
        n->mode = VN_LU;
        vn_queue(n, 0, acc, sizeof(acc));
        vn_mm_info(n);                                    /* network name (gsmnet.c: the real operator) */
        vn_release(n);
    } else if (pd == GSM48_PD_MM && mt == 0x24) {           /* CM SERVICE REQUEST */
        static const uint8_t acc[] = { GSM48_PD_MM, 0x21 };
        static const uint8_t rej[] = { GSM48_PD_MM, 0x22, 0x20 };
        if (len > 4)
            vn_save_mi(n, &m[4 + m[3]], end);
        if ((m[2] & 0x0F) == 4) {                           /* SMS */
            n->mode = VN_MO;
            vn_queue(n, 0, acc, sizeof(acc));
        } else if ((m[2] & 0x0F) == 8) {                    /* supplementary service (USSD codes) */
            n->mode = VN_SS;
            vn_queue(n, 0, acc, sizeof(acc));
        } else if ((m[2] & 0x0F) == 1 && n->cc == CC_NULL) {  /* MO call (not emergency) */
            n->mode = VN_CALL;
            vn_queue(n, 0, acc, sizeof(acc));
        } else {
            vn_queue(n, 0, rej, sizeof(rej));
            vn_release(n);
        }
    } else if (pd == GSM48_PD_MM && mt == 0x01) {           /* IMSI DETACH INDICATION */
        vn_release(n);
    } else if (pd == GSM48_PD_RR && mt == 0x27) {           /* PAGING RESPONSE */
        n->page_left = 0;
        if (n->cc == CC_MT_PAGE) {
            n->mode = VN_CALL;
            vn_cc_mt_setup(n);
        } else if (n->sms_pending) {
            n->mode = VN_MT;
            n->l[1].send_sabm = true;
            n->l[1].retx = 0;
        } else if (n->ss_page) {
            vn_ss_mt_start(n);
        } else {
            vn_release(n);
        }
    }
}

static void vn_l3_sms(VNet *n, const uint8_t *m, size_t len) {
    uint8_t ti = m[0] & 0xF0, mt = m[1], back = (uint8_t) ((ti ^ 0x80) | 0x09);

    if (mt == 0x01 && len >= 4 && m[2] + 3u <= len) {       /* CP-DATA */
        const uint8_t *rp = &m[3];
        size_t rl = m[2];
        vn_cp(n, back, 0x04, 0, 0);                         /* CP-ACK */
        if (rp[0] == 0x00 && rl >= 4) {                     /* RP-DATA MS -> network: SMS-SUBMIT */
            size_t i = 2;
            uint8_t ack[2] = { 0x03, rp[1] };
            i += 1 + rp[i];                                 /* RP-OA */
            if (i < rl)
                i += 1 + rp[i];                             /* RP-DA */
            n->stats[2]++;
            if (n->box.bridge) {
                if (n->box.mo_seq != n->box.mo_ack || i >= rl || i + 1 + rp[i] > rl || rp[i] > VN_SMS_MAX) {
                    uint8_t err[4] = { 0x05, rp[1], 1, 42 };   /* RP-ERROR, congestion */
                    n->box.stats[1]++;
                    vn_cp(n, back, 0x01, err, sizeof(err));
                    n->rp_acked = true;
                    return;
                }
                memcpy(n->box.mo, &rp[i + 1], rp[i]);
                n->box.mo_len = rp[i];
                n->box.mo_seq++;
                n->box.stats[0]++;
                /* el71-native: the bridge (Nokia modem) sends it; RP-ACK / RP-ERROR when its result is known
                 * (vn_mo_result), so EL71 only shows "sent" for an SMS the network took */
                n->mo_wait = true;
                n->mo_mr = rp[1];
                n->mo_back = back;
                n->mo_t = n->clk;
                return;
            } else {
                uint8_t err[4] = { 0x05, rp[1], 1, 38 };       /* RP-ERROR, network out of order (no relay) */
                vn_cp(n, back, 0x01, err, sizeof(err));
                n->rp_acked = true;
                return;
            }
            vn_cp(n, back, 0x01, ack, sizeof(ack));         /* CP-DATA (RP-ACK) */
            n->rp_acked = true;
        } else if (rp[0] == 0x02) {                         /* RP-ACK MS -> network: delivered */
            if (n->sms_pending && n->mt_bridge) {
                n->box.mt_state = VNB_MT_DELIVERED;
                n->box.stats[3]++;
            }
            n->sms_pending = false;
            n->stats[3]++;
            vn_release(n);
        } else {                                            /* RP-ERROR or else */
            if (n->sms_pending && n->mt_bridge)
                n->box.mt_state = VNB_MT_FAILED;
            n->sms_pending = false;
            vn_release(n);
        }
    } else if (mt == 0x04) {                                /* CP-ACK: MO done once it acks our RP-ACK */
        if (n->mode == VN_MO && n->rp_acked)
            vn_release(n);
    } else if (mt == 0x10) {                                /* CP-ERROR */
        vn_release(n);
    }
}


/* ---------------- call control (stage 5a) ---------------- */

static void vn_cc_send(VNet *n, uint8_t mt, const uint8_t *ie, size_t len) {
    uint8_t m[2 + 32];
    if (len > 32)
        return;
    m[0] = (uint8_t) (n->cc_ti | 3);
    m[1] = mt;
    if (len)
        memcpy(&m[2], ie, len);
    vn_queue(n, 0, m, 2 + len);
}

static void vn_cc_up_raw(VNet *n, uint8_t ev, uint8_t cause) {
    VnBox *b = &n->box;
    VnbCc *e;
    if ((uint8_t) (b->up_w - b->up_r) >= VNB_CC_N)
        return;
    e = &b->up[b->up_w % VNB_CC_N];
    e->ev = ev;
    e->cause = cause;
    e->len = 0;
    if (ev == VNB_CC_SETUP) {
        memcpy(e->num, n->cc_num, n->cc_nlen);
        e->len = n->cc_nlen;
    }
    b->up_w = (uint8_t) (b->up_w + 1);
}

/* an event to the far end of our call (bridge ring) */
static void vn_cc_up(VNet *n, uint8_t ev, uint8_t cause) {
    if (!n->cc_bridge)
        return;
    if (ev == VNB_CC_DISC) {
        if (n->cc_up_disc)
            return;
        n->cc_up_disc = true;
    }
    vn_cc_up_raw(n, ev, cause);
}

static void vn_cc_timer(VNet *n, uint8_t ev, unsigned sec) {
    n->cc_tev = ev;
    n->cc_t = n->clk + sec * VN_HZ;
}

/* the call is over: back to null, channel released */
static void vn_cc_clear(VNet *n) {
    n->cc = CC_NULL;
    n->cc_bridge = false;
    n->cc_tev = CT_NONE;
    if (n->active)
        vn_release(n);
}

/* the network hangs up (far end gone / busy / no answer) */
static void vn_cc_net_disc(VNet *n, uint8_t cause) {
    uint8_t ie[3] = { 2, 0xE0, (uint8_t) (0x80 | cause) };
    switch (n->cc) {
        case CC_NULL: case CC_DISC: case CC_REL:
            return;
        case CC_MT_PAGE:
            n->page_left = 0;
            n->cc = CC_NULL;
            n->cc_bridge = false;
            return;
    }
    vn_cc_send(n, 0x25, ie, sizeof(ie));                    /* DISCONNECT */
    n->cc = CC_DISC;
    vn_cc_timer(n, CT_GUARD, 10);
}

/* the dedicated channel went away under a call */
static void vn_cc_lost(VNet *n) {
    if (n->cc == CC_NULL || n->cc == CC_MT_PAGE)
        return;
    vn_cc_up(n, VNB_CC_DISC, 41);
    n->cc = CC_NULL;
    n->cc_bridge = false;
    n->cc_tev = CT_NONE;
}

/* ASSIGNMENT COMMAND: TCH/F + ACCHs, TS0, TSC 0, ARFCN 514 (not the BCCH carrier; our DSP fills every window
 * whatever the frequency), power 0, channel mode speech full rate v1. The MMI shows a call as connected / rings
 * only once the phone is on a TCH (5a: no speech frames, every TCH block carries FACCH). */
static void vn_cc_assign(VNet *n) {
    static const uint8_t ac[] = { GSM48_PD_RR, 0x2E, 0x08, 0x02, 0x02, 0x00, 0x63, 0x01 };
    if (!n->tch && !n->tch_go)
        vn_queue(n, 0, ac, sizeof(ac));
}

/* (el71-native) GSM 04.08 10.5.4.7 / 10.5.4.9 called / calling party BCD number, IE contents (after the length):
 * octet 3 = ext bit + type of number + numbering plan, [octet 3a when ext = 0: presentation/screening], BCD digits
 * (low nibble first, 0xF filler).  Text form: ['+'] digits "0-9*#abc"; '+' <-> type international (0x91), anything
 * else is sent as 0x81 (unknown, ISDN plan) and read back without '+'.  No country or prefix rules; at most
 * VNB_NUM_DIGITS digits.  encode returns the IE contents length (octet 3 + BCD), decode the text length. */
unsigned vn_bcd_number_encode(const char *num, unsigned len, uint8_t *out, unsigned max) {
    static const char dig[] = "0123456789*#abc";
    unsigned o = 0, nd = 0, i = 0;
    uint8_t half = 0;
    if (max < 1)
        return 0;
    if (len && num[0] == '+') {
        out[o++] = 0x91;
        i = 1;
    } else {
        out[o++] = 0x81;
    }
    for (; i < len && nd < VNB_NUM_DIGITS; i++) {
        char ch = num[i] >= 'A' && num[i] <= 'C' ? (char) (num[i] + 32) : num[i];
        const char *c = ch ? strchr(dig, ch) : NULL;
        if (!c)
            continue;                                       /* not a BCD digit */
        uint8_t d = (uint8_t) (c - dig);
        if (nd & 1) {
            out[o++] = (uint8_t) (half | d << 4);
        } else {
            if (o >= max)
                break;
            half = d;
        }
        nd++;
    }
    if (nd & 1)
        out[o++] = (uint8_t) (half | 0xF0);
    return o;
}

unsigned vn_bcd_number_decode(const uint8_t *v, unsigned l, char *out, unsigned max) {
    unsigned k = 1, o = 0, nd = 0;
    if (l < 1 || max < 1)
        return 0;
    if (!(v[0] & 0x80))
        k = 2;                                              /* octet 3a follows */
    if (((v[0] >> 4) & 7) == 1)
        out[o++] = '+';
    for (; k < l; k++) {
        uint8_t d[2] = { (uint8_t) (v[k] & 15), (uint8_t) (v[k] >> 4) };
        for (int j = 0; j < 2; j++)
            if (d[j] < 15 && o < max && nd < VNB_NUM_DIGITS) {
                out[o++] = "0123456789*#abc"[d[j]];
                nd++;
            }
    }
    return nd ? o : 0;                                      /* no digits: no number (not a bare '+') */
}

/* PAGING RESPONSE for an MT call: SETUP (speech, full rate; calling party number) */
static void vn_cc_mt_setup(VNet *n) {
    uint8_t ie[3 + 2 + 1 + VNB_NUM_DIGITS / 2], o = 0;
    n->cc_ti = 0x00;                                        /* network TI 0, flag 0: the MS answers with 0x8. */
    ie[o++] = 0x04; ie[o++] = 1; ie[o++] = 0xA0;            /* bearer capability: speech, full rate only */
    if (n->cc_nlen) {                                       /* calling party: 0x91 international / 0x81 */
        unsigned k = vn_bcd_number_encode(n->cc_num, n->cc_nlen, &ie[o + 2], (unsigned) sizeof(ie) - o - 2);
        if (k > 1) {
            ie[o++] = 0x5C;
            ie[o++] = (uint8_t) k;
            o = (uint8_t) (o + k);
        }
    }
    vn_cc_send(n, 0x05, ie, o);
    n->cc = CC_MT_PRES;
    n->cc_up_disc = false;
    vn_cc_timer(n, CT_NONE, 0);
}

/* start an MT call (from the bridge) */
static void vn_cc_mt(VNet *n, const char *num, uint8_t len, bool bridge) {
    if (n->active || n->cc != CC_NULL || !n->mi[0]) {
        if (bridge)
            vn_cc_up_raw(n, VNB_CC_DISC, 17);               /* user busy (the relay knows which call) */
        return;
    }
    if (len > sizeof(n->cc_num))
        len = sizeof(n->cc_num);
    memcpy(n->cc_num, num, len);
    n->cc_nlen = len;
    n->cc = CC_MT_PAGE;
    n->cc_bridge = bridge;
    n->cc_up_disc = false;
    n->page_left = VN_CALL_PAGE;
    n->stats[6]++;
}

static uint8_t vn_cc_state(const VNet *n) {
    static const uint8_t st[] = { 0, 3, 4, 8, 10, 6, 6, 9, 7, 12, 19 };
    return (uint8_t) (0xC0 | st[n->cc]);
}

static void vn_l3_cc(VNet *n, const uint8_t *m, size_t len) {
    uint8_t mt = m[1] & 0x3F, cause = 16;
    size_t i;

    if (mt == 0x05) {                                       /* SETUP (MO) */
        if (n->cc != CC_NULL || !n->box.bridge) {
            uint8_t ie[] = { 0x08, 2, 0xE0, (uint8_t) (0x80 | (n->cc != CC_NULL ? 17 : 38)) };
            uint8_t ti = n->cc_ti;
            n->cc_ti = (uint8_t) ((m[0] & 0xF0) ^ 0x80);
            vn_cc_send(n, 0x2A, ie, sizeof(ie));            /* RELEASE COMPLETE: busy / no relay */
            n->cc_ti = ti;
            if (n->cc == CC_NULL)
                vn_release(n);
            return;
        }
        n->cc_ti = (uint8_t) ((m[0] & 0xF0) ^ 0x80);
        n->cc_nlen = 0;
        for (i = 2; i < len;) {
            uint8_t iei = m[i];
            if (iei & 0x80) {                               /* type 1/2: one octet */
                i++;
                continue;
            }
            if (i + 1 >= len || i + 2 + m[i + 1] > len)
                break;
            if (iei == 0x5E && m[i + 1] >= 2)               /* called party BCD number (TON kept: '+') */
                n->cc_nlen = (uint8_t) vn_bcd_number_decode(&m[i + 2], m[i + 1], n->cc_num, sizeof(n->cc_num));
            i += 2 + m[i + 1];
        }
        vn_cc_send(n, 0x02, 0, 0);                          /* CALL PROCEEDING */
        vn_cc_assign(n);
        n->cc = CC_MO_PROC;
        n->cc_up_disc = false;
        n->stats[6]++;
        n->cc_bridge = true;
        vn_cc_up(n, VNB_CC_SETUP, 0);
        return;
    }
    if (len >= 5 && (mt == 0x25 || mt == 0x2D || mt == 0x2A) && m[2] >= 2)
        cause = m[4] & 0x7F;                                /* cause (DISCONNECT: LV right after the type) */
    switch (mt) {
        case 0x0F:                                          /* CONNECT ACKNOWLEDGE */
            if (n->cc == CC_MO_CONN)
                n->cc = CC_ACTIVE;
            break;
        case 0x08:                                          /* CALL CONFIRMED */
            if (n->cc == CC_MT_PRES) {
                n->cc = CC_MT_CONF;
                vn_cc_assign(n);
            }
            break;
        case 0x01:                                          /* ALERTING */
            if (n->cc == CC_MT_PRES || n->cc == CC_MT_CONF) {
                n->cc = CC_MT_RING;
                vn_cc_up(n, VNB_CC_ALERT, 0);
            }
            break;
        case 0x07:                                          /* CONNECT */
            if (n->cc == CC_MT_PRES || n->cc == CC_MT_CONF || n->cc == CC_MT_RING) {
                vn_cc_send(n, 0x0F, 0, 0);                  /* CONNECT ACKNOWLEDGE */
                n->cc = CC_ACTIVE;
                vn_cc_up(n, VNB_CC_CONNECT, 0);
            }
            break;
        case 0x25:                                          /* DISCONNECT (the phone hangs up) */
            if (n->cc == CC_NULL)
                break;
            vn_cc_up(n, VNB_CC_DISC, cause);
            vn_cc_send(n, 0x2D, 0, 0);                      /* RELEASE */
            n->cc = CC_REL;
            vn_cc_timer(n, CT_GUARD, 10);
            break;
        case 0x2D:                                          /* RELEASE (answer to our DISCONNECT) */
            vn_cc_send(n, 0x2A, 0, 0);                      /* RELEASE COMPLETE */
            if (n->cc != CC_NULL) {
                vn_cc_up(n, VNB_CC_DISC, cause);
                vn_cc_clear(n);
            }
            break;
        case 0x2A:                                          /* RELEASE COMPLETE */
            if (n->cc != CC_NULL) {
                vn_cc_up(n, VNB_CC_DISC, cause);
                vn_cc_clear(n);
            }
            break;
        case 0x34: {                                        /* STATUS ENQUIRY -> STATUS */
            uint8_t ie[4] = { 2, 0xE0, 0x80 | 30, vn_cc_state(n) };
            vn_cc_send(n, 0x3D, ie, sizeof(ie));
            break;
        }
        case 0x35:                                          /* START DTMF -> START DTMF ACKNOWLEDGE */
            if (len >= 4 && m[2] == 0x2C) {
                uint8_t ie[2] = { 0x2C, m[3] };
                vn_cc_send(n, 0x36, ie, sizeof(ie));
                if (n->cc_bridge && (uint8_t) (n->box.up_w - n->box.up_r) < VNB_CC_N) {   /* (el71-native) to the modem */
                    VnbCc *e = &n->box.up[n->box.up_w % VNB_CC_N];
                    e->ev = VNB_CC_DTMF_START;
                    e->cause = 0;
                    e->len = 1;
                    e->num[0] = (char) (m[3] & 0x7F);
                    n->box.up_w = (uint8_t) (n->box.up_w + 1);
                }
            }
            break;
        case 0x18:                                          /* (el71-native) HOLD -> HOLD ACKNOWLEDGE */
        case 0x1C:                                          /* RETRIEVE -> RETRIEVE ACKNOWLEDGE */
            if (n->cc == CC_ACTIVE) {
                vn_cc_send(n, (uint8_t) ((m[1] & 0x3F) + 1), 0, 0);
                if (n->cc_bridge)
                    vn_cc_up_raw(n, (m[1] & 0x3F) == 0x18 ? VNB_CC_HOLD : VNB_CC_RETRIEVE, 0);
            } else {
                uint8_t ie[3] = { 2, 0xE0, 0x80 | 98 };        /* REJECT: message not compatible with the call state */
                vn_cc_send(n, (uint8_t) ((m[1] & 0x3F) + 2), ie, sizeof(ie));
            }
            break;
        case 0x31:                                          /* STOP DTMF -> STOP DTMF ACKNOWLEDGE */
            vn_cc_send(n, 0x32, 0, 0);
            if (n->cc_bridge)
                vn_cc_up_raw(n, VNB_CC_DTMF_STOP, 0);
            break;
    }
}

/* the far end: events from the bridge (dn ring) */
static void vn_cc_far(VNet *n, uint8_t ev, uint8_t cause, const char *num, uint8_t nlen, bool bridge) {
    switch (ev) {
        case VNB_CC_SETUP:
            vn_cc_mt(n, num, nlen, bridge);
            break;
        case VNB_CC_ALERT:
            if (n->cc == CC_MO_PROC) {
                /* ALERTING: the phone plays its own ring-back; with cause 1 (remote alerting: the network's
                 * ring-back / announcement in band) progress indicator #8 (GSM coding, public network, in-band
                 * information available) so it listens to the line instead */
                static const uint8_t pi8[] = { 0x1E, 2, 0xE2, 0x88 };
                vn_cc_send(n, 0x01, cause == 1 ? pi8 : 0, cause == 1 ? sizeof(pi8) : 0);
                n->cc = CC_MO_DELIV;
            }
            break;
        case VNB_CC_CONNECT:
            if (n->cc == CC_MO_PROC || n->cc == CC_MO_DELIV) {
                vn_cc_send(n, 0x07, 0, 0);                  /* CONNECT */
                n->cc = CC_MO_CONN;
            }
            break;
        case VNB_CC_DISC:
            n->cc_up_disc = true;                           /* it knows */
            vn_cc_net_disc(n, cause ? cause : 16);
            break;
    }
}

/* vn_poll: far-end events and guard timers */
static void vn_cc_poll(VNet *n) {
    VnBox *b = &n->box;
    while (b->dn_r != b->dn_w) {
        const VnbCc *e = &b->dn[b->dn_r % VNB_CC_N];
        uint8_t ev = e->ev, cause = e->cause, len = e->len < sizeof(e->num) ? e->len : sizeof(e->num);
        char num[VNB_NUM_MAX];
        memcpy(num, e->num, len);
        b->dn_r = (uint8_t) (b->dn_r + 1);
        if (ev != VNB_CC_SETUP && !n->cc_bridge)
            continue;                                       /* not our call */
        vn_cc_far(n, ev, cause, num, len, true);
    }
    if (n->cc_bridge && !b->bridge && n->cc != CC_NULL) {   /* bridge gone */
        n->cc_up_disc = true;
        if (n->cc == CC_MT_PAGE) {
            n->page_left = 0;
            n->cc = CC_NULL;
            n->cc_bridge = false;
        } else {
            vn_cc_net_disc(n, 41);
        }
    }
    if (n->cc == CC_MT_PAGE && n->page_left == 0 && !n->active) {   /* no paging response */
        vn_cc_up(n, VNB_CC_DISC, 18);
        n->cc = CC_NULL;
        n->cc_bridge = false;
    }
    if (n->cc_tev != CT_NONE && (int32_t) (n->clk - n->cc_t) >= 0) {
        uint8_t ev = n->cc_tev;
        n->cc_tev = CT_NONE;
        switch (ev) {
            case CT_GUARD:                                  /* no RELEASE / RELEASE COMPLETE: give up */
                if (n->cc == CC_DISC || n->cc == CC_REL)
                    vn_cc_clear(n);
                break;
        }
    }

}

/* USSD (CM service 8, SS messages on SAPI 0, 3GPP 24.080/24.090), (el71-native) bridged to the modem:
 *  MO: EL71's REGISTER {invoke processUnstructuredSS-Request (59)} -> uq (VNB_UQ_REQ) -> bridge -> network.
 *  The network's turns come back in ua:
 *    VNB_UA_FINAL  -> RELEASE COMPLETE {returnResult 59 (string)}, session over
 *    VNB_UA_MENU   -> FACILITY {invoke unstructuredSS-Request (60)}: EL71 shows it, the user's answer comes as
 *                     FACILITY {returnResult (string)} -> uq (VNB_UQ_REPLY)
 *    VNB_UA_NOTIFY -> FACILITY {invoke unstructuredSS-Notify (61)}, EL71 acks it (empty returnResult)
 *    VNB_UA_END    -> RELEASE COMPLETE without a component (network released / failed)
 *  EL71 ends (RELEASE COMPLETE, returnError, reject) or a timeout -> uq (VNB_UQ_CANCEL).
 *  Network-initiated MENU/NOTIFY with no session: paging, then REGISTER {invoke 60/61} from the network side.
 *  Strings to EL71: GSM 7-bit (DCS 0x0F) when every character is in the default alphabet, else UCS2 (DCS 0x48,
 *  <= 80 characters). From EL71: 7-bit / 8-bit / UCS2 decoded to ASCII (codes and menu digits). */
#define VN_SS_WAIT (30 * VN_HZ)    /* network's answer */
#define VN_SS_MENU (180 * VN_HZ)   /* the user reading / typing in a menu */
#define VN_SS_PAGE 120             /* CCCH blocks of paging for a network-initiated USSD (~28 s) */
static int vn_ber(const uint8_t *m, size_t len, size_t *i, uint8_t *tag, size_t *l) {
    if (*i + 2 > len)
        return 0;
    *tag = m[(*i)++];
    *l = m[(*i)++];
    if (*l == 0x81 && *i < len)
        *l = m[(*i)++];
    else if (*l > 0x7F)
        return 0;
    return *i + *l <= len;
}

/* tag + BER length of n content bytes (short or 0x81 form) at o; returns the header size */
static size_t vn_tl(uint8_t *o, uint8_t tag, size_t n) {
    o[0] = tag;
    if (n < 0x80) {
        o[1] = (uint8_t) n;
        return 2;
    }
    o[1] = 0x81;
    o[2] = (uint8_t) n;
    return 3;
}

/* GSM 03.38 default alphabet code of a UCS2 character, -1 = not in it (the plain ASCII subset only) */
static int vn_gsm7(uint16_t c) {
    if (c == '@') return 0x00;
    if (c == '$') return 0x02;
    if (c == '_') return 0x11;
    if (c == '\n' || c == '\r' || c == ' ' || c == '!' || c == '"' || c == '#' || (c >= '%' && c <= '?') ||
        (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z'))
        return c;
    return -1;
}

/* USSD string for EL71 from UCS2 big-endian: 7-bit packed or UCS2; returns its length, *dcs */
static size_t vn_ussd_enc(const uint8_t *u, size_t nb, uint8_t *out, uint8_t *dcs) {
    size_t nc = nb / 2, i;
    bool g = true;
    for (i = 0; i < nc && g; i++)
        g = vn_gsm7((uint16_t) (u[2 * i] << 8 | u[2 * i + 1])) >= 0;
    if (g) {
        if (nc > 182)
            nc = 182;
        size_t ob = (nc * 7 + 7) / 8;
        memset(out, 0, ob);
        for (i = 0; i < nc; i++) {
            unsigned v = (unsigned) vn_gsm7((uint16_t) (u[2 * i] << 8 | u[2 * i + 1])), bit = (unsigned) i * 7;
            out[bit / 8] |= (uint8_t) (v << (bit % 8));
            if (bit % 8 > 1)
                out[bit / 8 + 1] |= (uint8_t) (v >> (8 - bit % 8));
        }
        if (nc % 8 == 7)
            out[ob - 1] |= 0x0D << 1;   /* 23.038: a CR in the spare 7 bits, not read as '@' */
        *dcs = 0x0F;
        return ob;
    }
    if (nc > 80)
        nc = 80;
    memcpy(out, u, nc * 2);
    *dcs = 0x48;
    return nc * 2;
}

/* send an SS message: mt 0x2A RELEASE COMPLETE / 0x3A FACILITY / 0x3B REGISTER; comp 0 = no Facility IE,
 * 0xA1 = invoke {our invoke id, op, string}, 0xA2 = returnResult {EL71's invoke id, op, string} */
static void vn_ss_send(VNet *n, uint8_t mt, uint8_t comp, uint8_t op, const uint8_t *u, size_t nb) {
    uint8_t msg[VN_L3_MAX], par[176], body[200], str[168], dcs = 0x0F;
    size_t o = 0, k = 0, pl = 0;
    msg[o++] = (uint8_t) (n->ss_ti | 0x0B);
    msg[o++] = mt;
    if (comp) {
        if (u && nb) {
            size_t sl = vn_ussd_enc(u, nb, str, &dcs);
            size_t inner = 3 + (sl < 0x80 ? 2 : 3) + sl;
            pl = vn_tl(par, 0x30, inner);
            par[pl++] = 0x04; par[pl++] = 0x01; par[pl++] = dcs;
            pl += vn_tl(&par[pl], 0x04, sl);
            memcpy(&par[pl], str, sl);
            pl += sl;
        }
        if (comp == 0xA2) {
            size_t seq = 3 + pl, rr = 3 + (pl ? (seq < 0x80 ? 2 : 3) + seq : 0);
            k += vn_tl(body, 0xA2, rr);
            body[k++] = 0x02; body[k++] = 0x01; body[k++] = n->ss_inv;
            if (pl) {
                k += vn_tl(&body[k], 0x30, seq);
                body[k++] = 0x02; body[k++] = 0x01; body[k++] = op;
            }
        } else {
            k += vn_tl(body, 0xA1, 6 + pl);
            body[k++] = 0x02; body[k++] = 0x01; body[k++] = n->ss_myinv;
            body[k++] = 0x02; body[k++] = 0x01; body[k++] = op;
        }
        memcpy(&body[k], par, pl);
        k += pl;
        if (mt != 0x3A)                                     /* FACILITY: Facility is mandatory LV (no IEI) */
            msg[o++] = 0x1C;                                /* REGISTER / RELEASE COMPLETE: TLV */
        msg[o++] = (uint8_t) k;
        memcpy(&msg[o], body, k);
        o += k;
    }
    vn_queue(n, 0, msg, o);
    vn_trace_rest(n, msg, o);
}

/* the Facility IE's component: tag (0xA1 invoke, 0xA2 returnResult, 0xA3 returnError, 0xA4 reject, 0 none),
 * invoke id, operation, the USSD string as ASCII (7-bit / 8-bit / UCS2 low bytes) */
static uint8_t vn_ss_comp(const uint8_t *m, size_t len, uint8_t *inv, uint8_t *op, char *out, size_t *ko) {
    size_t i = 2, j, l, ce, pe, sl = 0;
    uint8_t tag, comp, dcs = 0x0F;
    const uint8_t *str = 0;
    *ko = 0;
    *op = 0;
    if ((m[1] & 0x3F) == 0x3A) {                            /* FACILITY: mandatory LV right after the type */
        i = 1;
    } else {
        while (i < len && m[i] != 0x1C)                     /* REGISTER / RELEASE COMPLETE: Facility TLV */
            i += (m[i] & 0x80) ? 1 : 2 + (i + 1 < len ? m[i + 1] : len);
    }
    if (i + 2 > len || i + 2 + m[i + 1] > len)
        return 0;
    ce = i + 2 + m[i + 1];
    j = i + 2;
    if (!vn_ber(m, ce, &j, &comp, &l))
        return 0;
    ce = j + l;
    if (vn_ber(m, ce, &j, &tag, &l) && tag == 0x02 && l == 1)
        *inv = m[j];
    j += l;
    if (comp == 0xA1) {
        if (j < ce && m[j] == 0x80 && vn_ber(m, ce, &j, &tag, &l))   /* linkedID */
            j += l;
        if (vn_ber(m, ce, &j, &tag, &l) && tag == 0x02 && l == 1)
            *op = m[j];
        j += l;
    } else if (comp == 0xA2) {
        if (!vn_ber(m, ce, &j, &tag, &l) || tag != 0x30)
            return comp;                                    /* empty result (ack of a notify) */
        ce = j + l;
        if (vn_ber(m, ce, &j, &tag, &l) && tag == 0x02 && l == 1)
            *op = m[j];
        j += l;
    } else {
        return comp;
    }
    if (vn_ber(m, ce, &j, &tag, &l) && tag == 0x30) {
        pe = j + l;
        if (vn_ber(m, pe, &j, &tag, &l) && tag == 0x04 && l == 1)
            dcs = m[j];
        j += l;
        if (vn_ber(m, pe, &j, &tag, &l) && tag == 0x04) {
            str = &m[j];
            sl = l;
        }
    }
    if (!str)
        return comp;
    if (((dcs & 0xF0) == 0x40 && (dcs & 0x0C) == 0x08) || dcs == 0x11) {          /* UCS2 (0x11: language first) */
        for (size_t c = dcs == 0x11 ? 2 : 0; c + 1 < sl && *ko < VNB_USSD_Q; c += 2) {
            uint16_t w = (uint16_t) (str[c] << 8 | str[c + 1]);
            out[(*ko)++] = (char) (w < 0x80 ? w : '?');
        }
    } else if ((dcs & 0xF0) == 0x40 && (dcs & 0x0C) == 0x04) {                  /* 8-bit */
        for (size_t c = 0; c < sl && *ko < VNB_USSD_Q; c++)
            out[(*ko)++] = (char) str[c];
    } else {                                                                     /* GSM 7-bit packed */
        size_t nc = sl * 8 / 7;
        for (size_t c = 0; c < nc && *ko < VNB_USSD_Q; c++) {
            size_t bit = c * 7;
            uint16_t w = (uint16_t) (str[bit / 8] | (bit / 8 + 1 < sl ? str[bit / 8 + 1] << 8 : 0));
            char ch = (char) ((w >> (bit % 8)) & 0x7F);
            if (ch == 0x0D || (c == nc - 1 && ch == 0))
                break;
            out[(*ko)++] = ch == 0x00 ? '@' : ch == 0x02 ? '$' : ch == 0x11 ? '_' : ch;
        }
    }
    return comp;
}

/* EL71 -> bridge */
static void vn_uq(VNet *n, uint8_t kind, const char *s, size_t k) {
    if (k > VNB_USSD_Q)
        k = VNB_USSD_Q;
    if (s && k)
        memcpy(n->box.uq, s, k);
    n->box.uq_len = (uint8_t) k;
    n->box.uq_kind = kind;
    n->box.uq_seq = (uint8_t) (n->box.uq_seq + 1);          /* last: the bridge takes it from here */
}

/* session over: tell the bridge (cancel) if it still had a turn coming, free the channel */
static void vn_ss_end(VNet *n, bool cancel) {
    if (cancel && n->ss_st != SS_NONE)
        vn_uq(n, VNB_UQ_CANCEL, 0, 0);
    n->ss_st = SS_NONE;
    n->ss_mt = false;
    n->ss_last = false;
    if (n->active)
        vn_release(n);
}

static void vn_l3_ss(VNet *n, const uint8_t *m, size_t len) {
    uint8_t mt = m[1] & 0x3F, inv = 1, op = 0, comp;
    char req[VNB_USSD_Q];
    size_t k = 0;

    comp = vn_ss_comp(m, len, &inv, &op, req, &k);
    vn_trace_rest(n, m, len);
    vn_trace(n, 'W', (const uint8_t *) req, k > 14 ? 14 : k);
    if (mt == 0x3B && !(m[0] & 0x80)) {                     /* REGISTER from EL71: a new MO session */
        if (n->ss_st != SS_NONE)
            vn_uq(n, VNB_UQ_CANCEL, 0, 0);
        n->ss_ti = (uint8_t) ((m[0] & 0xF0) ^ 0x80);
        n->ss_inv = inv;
        n->ss_myinv = (uint8_t) (inv + 0x40);               /* our invokes: ids apart from EL71's */
        n->ss_mt = false;
        n->ss_st = SS_NONE;
        if (comp != 0xA1 || op != 59 || !n->box.bridge || !k) {
            vn_ss_send(n, 0x2A, 0, 0, 0, 0);                 /* not USSD / no bridge: request fails */
            vn_ss_end(n, false);
            return;
        }
        vn_uq(n, VNB_UQ_REQ, req, k);
        n->ss_st = SS_NET;
        n->ss_t = n->clk;
        return;
    }
    if (mt == 0x3A && n->ss_st == SS_MS && comp == 0xA2) {   /* FACILITY: EL71's answer to our invoke */
        if (n->ss_op == 61) {                                /* notify acknowledged */
            if (n->ss_mt) {
                bool last = n->ss_last;
                vn_ss_send(n, 0x2A, 0, 0, 0, 0);
                vn_ss_end(n, false);
                if (!last)
                    vn_uq(n, VNB_UQ_CANCEL, 0, 0);           /* a lone notify: release the network side */
            } else {
                n->ss_st = SS_NET;
                n->ss_t = n->clk;
            }
            return;
        }
        vn_uq(n, VNB_UQ_REPLY, req, k);                     /* the user's menu choice */
        n->ss_st = SS_NET;
        n->ss_t = n->clk;
        return;
    }
    if (mt != 0x2A && n->ss_st != SS_NONE)                  /* returnError / reject / unexpected: end it */
        vn_ss_send(n, 0x2A, 0, 0, 0, 0);
    vn_ss_end(n, true);                                     /* RELEASE COMPLETE from EL71 (or the above) */
}

/* vn_poll: the network's USSD turns, timeouts, network-initiated sessions */
static void vn_ss_poll(VNet *n) {
    VnBox *b = &n->box;
    if (b->ua_seq != b->ua_ack) {
        uint8_t a[VNB_USSD_A], kind = b->ua_kind;
        size_t na = b->ua_len <= VNB_USSD_A ? b->ua_len : VNB_USSD_A;
        memcpy(a, b->ua, na);
        b->ua_ack = b->ua_seq;
        if (n->ss_st != SS_NONE && n->active) {
            if (kind == VNB_UA_MENU || kind == VNB_UA_NOTIFY) {
                n->ss_myinv++;
                n->ss_op = kind == VNB_UA_MENU ? 60 : 61;
                vn_ss_send(n, 0x3A, 0xA1, n->ss_op, a, na);
                n->ss_st = SS_MS;
                n->ss_t = n->clk;
            } else if (kind == VNB_UA_FINAL && na && n->ss_mt) {
                /* network-initiated session: the last text as a notify; EL71's ack ends the session */
                n->ss_myinv++;
                n->ss_op = 61;
                vn_ss_send(n, 0x3A, 0xA1, 61, a, na);
                n->ss_st = SS_MS;
                n->ss_last = true;
                n->ss_t = n->clk;
            } else {
                if (kind == VNB_UA_FINAL && na && !n->ss_mt)
                    vn_ss_send(n, 0x2A, 0xA2, 59, a, na);
                else
                    vn_ss_send(n, 0x2A, 0, 0, 0, 0);
                vn_ss_end(n, false);
            }
        } else if (n->ss_st == SS_NONE && (kind == VNB_UA_MENU || kind == VNB_UA_NOTIFY)) {
            if (!n->active && !n->ss_page && !n->sms_pending && n->cc == CC_NULL && n->mi[0]) {
                memcpy(n->ss_ptext, a, na);                 /* network-initiated: page EL71 first */
                n->ss_plen = (uint16_t) na;
                n->ss_pkind = kind;
                n->ss_page = true;
                n->page_left = VN_SS_PAGE;
            } else {
                vn_uq(n, VNB_UQ_CANCEL, 0, 0);              /* busy: the network gets a release */
            }
        }
        return;
    }
    if (n->ss_st != SS_NONE && !n->active) {
        vn_ss_end(n, true);                                 /* channel lost */
    } else if (n->ss_st == SS_NET && (int32_t) (n->clk - n->ss_t) > VN_SS_WAIT) {
        vn_ss_send(n, 0x2A, 0, 0, 0, 0);
        vn_ss_end(n, true);
    } else if (n->ss_st == SS_MS && (int32_t) (n->clk - n->ss_t) > VN_SS_MENU) {
        vn_ss_send(n, 0x2A, 0, 0, 0, 0);
        vn_ss_end(n, true);
    }
    if (n->ss_page && n->page_left == 0 && !n->active) {   /* no paging response */
        n->ss_page = false;
        vn_uq(n, VNB_UQ_CANCEL, 0, 0);
    }
}

/* PAGING RESPONSE for a network-initiated USSD: REGISTER {invoke USSR/USSN} */
static void vn_ss_mt_start(VNet *n) {
    n->ss_page = false;
    n->mode = VN_SS;
    n->ss_mt = true;
    n->ss_ti = 0x00;                                        /* TI 0, flag 0: the network originates */
    n->ss_myinv = 1;
    n->ss_op = n->ss_pkind == VNB_UA_MENU ? 60 : 61;
    vn_ss_send(n, 0x3B, 0xA1, n->ss_op, n->ss_ptext, n->ss_plen);
    n->ss_st = SS_MS;
    n->ss_t = n->clk;
}

static void vn_l3(VNet *n, int s, const uint8_t *m, size_t len) {
    if (len < 2 || (n->release && s == 0))
        return;
    vn_trace(n, 'U', m, len);
    n->stats[0]++;
    if (s == 0 && (m[0] & 0x0F) == 3)
        vn_l3_cc(n, m, len);
    else if (s == 0 && (m[0] & 0x0F) == 0x0B)
        vn_l3_ss(n, m, len);
    else if (s == 0)
        vn_l3_mm_rr(n, m, len);
    else if ((m[0] & 0x0F) == 0x09)
        vn_l3_sms(n, m, len);
}

static void vn_ack(VnLink *l, uint8_t nr) {
    if (!l->unack || nr != ((l->vs + 1) & 7))
        return;
    l->vs = nr;
    l->unack = false;
    l->retx = 0;
    l->sent_off += l->sent_len;
    if (l->sent_off < l->q[l->qh].len)
        return;
    l->sent_off = 0;
    l->qh = (l->qh + 1) % VN_QUEUE;
    l->qn--;
}

/* uplink SDCCH block (LAPDm, 23 bytes) */
static void vn_rx(VNet *n, const uint8_t *b) {
    uint8_t sapi = (b[0] >> 2) & 7, c = b[1], len = b[2] >> 2;
    bool more = b[2] & 2;
    int s = sapi == 0 ? 0 : sapi == 3 ? 1 : -1;
    VnLink *l;

    if (!n->active || s < 0 || !(b[0] & 1) || !(b[2] & 1)) {
        n->stats[5]++;
        return;
    }
    if (len > LAPDM_SDCCH_INFO_BYTES)
        len = LAPDM_SDCCH_INFO_BYTES;
    l = &n->l[s];
    if ((c & 1) == 0) {                                     /* I */
        uint8_t ns = (c >> 1) & 7;
        vn_ack(l, c >> 5);
        l->send_rr = true;
        if (!l->est || ns != l->vr)
            return;
        l->vr = (l->vr + 1) & 7;
        if (l->rx.len + len > VN_L3_MAX) {
            l->rx.len = 0;
            return;
        }
        memcpy(&l->rx.data[l->rx.len], &b[3], len);
        l->rx.len += len;
        if (!more) {
            uint16_t rl = l->rx.len;
            l->rx.len = 0;
            vn_l3(n, s, l->rx.data, rl);
        }
        return;
    }
    if ((c & 3) == 1) {                                     /* RR / RNR / REJ */
        vn_ack(l, c >> 5);
        if (c & 0x10)
            l->send_rr = true;
        return;
    }
    switch (c & 0xEF) {
        case LAPDM_CONTROL_SABM:
            if (!l->est) {
                l->est = true;
                l->vs = l->vr = 0;
                l->unack = false;
                l->sent_off = 0;
                memcpy(l->ua_info.data, &b[3], len);
                l->ua_info.len = len;
                if (len)
                    vn_l3(n, s, &b[3], len);
            }
            l->send_ua = true;
            break;
        case LAPDM_CONTROL_UA:
            if (l->send_sabm) {
                l->send_sabm = false;
                l->est = true;
                l->vs = l->vr = 0;
                l->retx = 0;
                if (s == 1 && n->mode == VN_MT)
                    vn_deliver(n);
            }
            break;
        case LAPDM_CONTROL_DISC:
            l->send_ua = true;
            l->ua_info.len = 0;
            l->disc = true;
            break;
        case 0x0F:                                          /* DM */
            if (l->send_sabm || l->est)
                vn_release(n);
            vn_link_reset(l, l->sapi);
            break;
    }
}

static void vn_frame(uint8_t *b, uint8_t addr, uint8_t ctrl, const uint8_t *info, size_t len, bool more) {
    b[0] = addr;
    b[1] = ctrl;
    b[2] = (uint8_t) ((len << 2) | (more ? 2 : 0) | 1);
    if (len)
        memcpy(&b[3], info, len);
}

/* one downlink frame of a link, false if it has nothing to send */
static bool vn_link_tx(VNet *n, VnLink *l, uint8_t *b) {
    uint8_t cmd = (uint8_t) ((l->sapi << 2) | 3), rsp = (uint8_t) ((l->sapi << 2) | 1);

    if (l->send_ua) {
        l->send_ua = false;
        vn_frame(b, rsp, LAPDM_CONTROL_UA | LAPDM_CONTROL_PF, l->ua_info.data, l->ua_info.len, false);
        if (l->disc) {
            vn_link_reset(l, l->sapi);
            if (l == &n->l[0])
                vn_channel_end(n);
        }
        return true;
    }
    if (l->send_sabm) {
        if (++l->retx > LAPDM_N200) {
            l->send_sabm = false;
            vn_release(n);
            return false;
        }
        vn_frame(b, cmd, LAPDM_CONTROL_SABM | LAPDM_CONTROL_PF, 0, 0, false);
        return true;
    }
    if (l->est && l->qn > 0) {
        const VnMsg *m = &l->q[l->qh];
        size_t rem = m->len - l->sent_off, len = rem < LAPDM_SDCCH_INFO_BYTES ? rem : LAPDM_SDCCH_INFO_BYTES;
        if (l->unack && ++l->retx > LAPDM_N200) {
            vn_release(n);
            vn_link_reset(l, l->sapi);
            return false;
        }
        l->unack = true;
        l->sent_len = (uint16_t) len;
        l->send_rr = false;
        if (l->sapi == 0 && !n->tch && m->len >= 2 && m->data[0] == GSM48_PD_RR && m->data[1] == 0x2E)
            n->tch_go = true;
        vn_frame(b, cmd, (uint8_t) ((l->vr << 5) | (l->vs << 1)), &m->data[l->sent_off], len, len < rem);
        return true;
    }
    if (l->send_rr) {
        l->send_rr = false;
        vn_frame(b, rsp, (uint8_t) ((l->vr << 5) | LAPDM_CONTROL_RR), 0, 0, false);
        return true;
    }
    return false;
}

static void vn_sdcch_tx(VNet *n, uint8_t *b) {
    memset(b, GSM_MACBLOCK_PADDING, GSM_XCCH_BLOCK_BYTES);
    if (n->release_req && n->l[1].qn == 0 && !n->l[1].send_sabm)
        vn_release_now(n);
    if (n->active && (vn_link_tx(n, &n->l[0], b) || vn_link_tx(n, &n->l[1], b))) {
        n->idle = 0;
        return;
    }
    vn_frame(b, 0x01, LAPDM_CONTROL_UI, 0, 0, false);
    if (n->active && n->release && n->l[0].qn == 0 && ++n->idle > VN_IDLE_END)
        vn_channel_end(n);
}

/* TCH block (every 4 TCH frames, 20 ms): LAPDm gets a turn every 8th block (~160 ms, as T200 on the SDCCH where
 * every block is ~235 ms apart); true = b is a FACCH frame to steal the block for, false = a speech block */
static bool vn_facch_tx(VNet *n, uint8_t *b) {
    if (++n->facch_n < 8)
        return false;
    n->facch_n = 0;
    vn_sdcch_tx(n, b);
    return !(b[0] == 0x01 && b[1] == LAPDM_CONTROL_UI && b[2] == 0x01);   /* not just a fill frame */
}

/* PAGING REQUEST TYPE 1 for the phone's IMSI */
static void vn_paging(VNet *n, uint8_t *b) {
    size_t o = 0;
    memset(b, GSM_MACBLOCK_PADDING, GSM_XCCH_BLOCK_BYTES);
    b[o++] = (uint8_t) (((3 + 1 + n->mi[0]) << 2) | 1);
    b[o++] = GSM48_PD_RR;
    b[o++] = GSM48_MT_RR_PAGING_REQUEST_1;
    b[o++] = 0x00;                       /* page mode normal, channel needed: any */
    memcpy(&b[o], n->mi, 1 + n->mi[0]);
    n->stats[4]++;
}

/* CCCH block time (vcell_ccch_dequeue): a bridge SMS waiting -> SMS-DELIVER + paging; paging over without an
 * answer -> the pending SMS is dropped */
static void vn_poll(VNet *n) {
    VnBox *b = &n->box;
    if (b->magic != VNB_MAGIC) {
        memset(b, 0, sizeof(*b));
        if (n->mi[0])
            memcpy(b->imsi, n->mi, 1 + n->mi[0]);
        b->magic = VNB_MAGIC;
    }
    n->clk++;
    if (n->active && n->tch && (int32_t) (n->clk - n->tch_ul) > 6 * VN_HZ)
        vn_channel_end_why(n, 1);   /* no uplink on the TCH for 6 s: the phone is gone (call lost, back on the BCCH) */
    vn_cc_poll(n);
    vn_ss_poll(n);
    if (n->active)
        return;
    if (n->sms_pending && n->paging && n->page_left == 0) {
        if (n->mt_bridge)
            b->mt_state = VNB_MT_FAILED;
        n->sms_pending = false;
        n->paging = false;
    }
    if (n->sms_pending || n->ss_page || n->cc != CC_NULL || b->mt_seq == b->mt_ack || !n->mi[0])
        return;
    b->stats[2]++;
    if (b->mt_len > VN_SMS_MAX || !vn_submit_to_deliver(n, b->mt, b->mt_len, b->mt_oa)) {
        b->mt_state = VNB_MT_FAILED;
        b->mt_ack = b->mt_seq;                              /* state first, then ack: the bridge reads it after */
        return;
    }
    b->mt_state = VNB_MT_PAGING;
    b->mt_ack = b->mt_seq;
    n->sms_pending = true;
    n->mt_bridge = true;
    n->page_left = VN_PAGE_BLOCKS;
    n->paging = true;
}
