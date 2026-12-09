/* vnet.inc - copied from gsmnet/dspfake/src/vnet.c (GPL-2.0-or-later, ran on a real EL71 2026-11-21/22) and included
 * by vdsp.c.  Changes: MM INFORMATION from the operator name (vn_mm_info, vdsp.c) instead of "Virtual Network".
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
    char cc_num[13];           /* MO: called number, MT: calling number */
    bool tch;                  /* the phone is on our TCH/F (vcell.c makes the TCH bursts) */
    bool tch_go;               /* ASSIGNMENT COMMAND went out on the SDCCH: switch after that block */
    uint8_t facch_n;           /* FACCH blocks since the last LAPDm frame (pacing, see vn_facch_tx) */
    bool sp_on;                /* the speech ring has filled up once (jitter buffer), frames are being played */
    uint32_t tch_ul;           /* clk of the last uplink block on the TCH: L1 hands one over every block, fill
                                * frames too (emulator: 2450 in a row), so silence = the phone has left the TCH */
    bool off;                  /* no bridge for VCELL_OFF_FRAMES: the cell is not on the air (phone: no network) */
    uint16_t off_cnt;          /* frames without a bridge */
    bool ss_wait;              /* USSD request sent to the relay, answer pending */
    uint8_t ss_ti, ss_inv;     /* its TI octet for our reply (flag flipped), invoke id */
    uint32_t ss_t;             /* clk when it went out */
    VnBox box;
} VNet;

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
        vn_mm_info(n);                                    /* network name (vdsp.c: the real operator) */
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

/* PAGING RESPONSE for an MT call: SETUP (speech, full rate; calling party number) */
static void vn_cc_mt_setup(VNet *n) {
    uint8_t ie[4 + 3 + 7], o = 0, i;
    n->cc_ti = 0x00;                                        /* network TI 0, flag 0: the MS answers with 0x8. */
    ie[o++] = 0x04; ie[o++] = 1; ie[o++] = 0xA0;            /* bearer capability: speech, full rate only */
    if (n->cc_nlen) {
        uint8_t nb = (uint8_t) ((n->cc_nlen + 1) / 2);
        ie[o++] = 0x5C; ie[o++] = (uint8_t) (1 + nb); ie[o++] = 0x81;   /* calling party: unknown / ISDN */
        for (i = 0; i < nb; i++) {
            uint8_t lo = (uint8_t) (n->cc_num[2 * i] - '0');
            uint8_t hi = 2 * i + 1 < n->cc_nlen ? (uint8_t) (n->cc_num[2 * i + 1] - '0') : 15;
            ie[o++] = (uint8_t) ((lo & 15) | hi << 4);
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
            if (iei == 0x5E && m[i + 1] >= 2) {             /* called party BCD number */
                size_t k;
                for (k = i + 3; k < i + 2 + m[i + 1] && n->cc_nlen < sizeof(n->cc_num); k++) {
                    uint8_t d[2] = { (uint8_t) (m[k] & 15), (uint8_t) (m[k] >> 4) };
                    for (int j = 0; j < 2 && n->cc_nlen < sizeof(n->cc_num); j++)
                        if (d[j] < 15)
                            n->cc_num[n->cc_nlen++] = "0123456789*#abc"[d[j]];
                }
            }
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
            }
            break;
        case 0x31:                                          /* STOP DTMF -> STOP DTMF ACKNOWLEDGE */
            vn_cc_send(n, 0x32, 0, 0);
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
                vn_cc_send(n, 0x01, 0, 0);                  /* ALERTING (the phone plays its own ring-back) */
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
        char num[13];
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

/* USSD (CM service 8, SS REGISTER with processUnstructuredSS-Request): the request text goes to the relay through
 * the bridge mailbox (uq), the relay's answer (ua, UCS2) comes back as RELEASE COMPLETE + returnResult (DCS 0x48).
 * No bridge or no answer in VN_SS_WAIT: RELEASE COMPLETE without a result (the phone shows the request failed). */
#define VN_SS_WAIT (20 * VN_HZ)   /* PHONE 30all: one answer took > 8 s over bt-pan */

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

static void vn_ss_done(VNet *n, const uint8_t *ucs2, size_t nt) {
    uint8_t rc[24 + VNB_USSD_A], body[16 + VNB_USSD_A];
    size_t o = 0, k, inner, seq, rr;

    n->ss_wait = false;
    rc[o++] = (uint8_t) (n->ss_ti | 0x0B);
    rc[o++] = 0x2A;                                         /* RELEASE COMPLETE */
    if (ucs2 && nt) {
        if (nt > VNB_USSD_A)
            nt = VNB_USSD_A;
        /* returnResult { invokeID, SEQUENCE { opcode 59, SEQUENCE { dcs 0x48, ussd-String } } } built inside out */
        inner = 3 + (nt < 0x80 ? 2 : 3) + nt;               /* 04 01 48 + 04 L str */
        seq = 3 + (inner < 0x80 ? 2 : 3) + inner;           /* 02 01 3B + 30 L inner */
        rr = 3 + (seq < 0x80 ? 2 : 3) + seq;                /* 02 01 inv + 30 L seq */
        k = 0;
        k += vn_tl(&body[k], 0xA2, rr);
        body[k++] = 0x02; body[k++] = 0x01; body[k++] = n->ss_inv;
        k += vn_tl(&body[k], 0x30, seq);
        body[k++] = 0x02; body[k++] = 0x01; body[k++] = 0x3B;
        k += vn_tl(&body[k], 0x30, inner);
        body[k++] = 0x04; body[k++] = 0x01; body[k++] = 0x48;
        k += vn_tl(&body[k], 0x04, nt);
        memcpy(&body[k], ucs2, nt);
        k += nt;
        rc[o++] = 0x1C;                                     /* Facility IE (length: one octet) */
        rc[o++] = (uint8_t) k;
        memcpy(&rc[o], body, k);
        o += k;
    }
    vn_queue(n, 0, rc, o);
    vn_release(n);
}

static void vn_l3_ss(VNet *n, const uint8_t *m, size_t len) {
    uint8_t mt = m[1] & 0x3F, tag, inv = 1, dcs = 0x0F;
    const uint8_t *str = 0;
    size_t i = 2, l, sl = 0, k = 0;
    char req[VNB_USSD_Q];

    if (mt != 0x3B) {                                       /* not REGISTER (RELEASE COMPLETE, FACILITY): done */
        n->ss_wait = false;
        vn_release(n);
        return;
    }
    while (i < len && m[i] != 0x1C)                         /* Facility IE */
        i += (m[i] & 0x80) ? 1 : 2 + (i + 1 < len ? m[i + 1] : len);
    if (i + 2 <= len) {
        size_t fe = i + 2 + m[i + 1], j = i + 2;
        if (fe <= len && vn_ber(m, fe, &j, &tag, &l) && tag == 0xA1) {    /* invoke */
            size_t ce = j + l;
            if (vn_ber(m, ce, &j, &tag, &l) && tag == 0x02 && l == 1)
                inv = m[j];
            j += l;
            if (vn_ber(m, ce, &j, &tag, &l))                /* operation code */
                j += l;
            if (vn_ber(m, ce, &j, &tag, &l) && tag == 0x30) {
                size_t pe = j + l;
                if (vn_ber(m, pe, &j, &tag, &l) && tag == 0x04 && l == 1)
                    dcs = m[j];
                j += l;
                if (vn_ber(m, pe, &j, &tag, &l) && tag == 0x04) {
                    str = &m[j];
                    sl = l;
                }
            }
        }
    }
    if (str && !((dcs & 0xC0) == 0x40 && (dcs & 0x0C) != 0)) {   /* GSM 7-bit packed (0x0F etc.) */
        size_t nc = sl * 8 / 7;
        for (size_t c = 0; c < nc && k < sizeof(req); c++) {
            size_t bit = c * 7;
            uint16_t w = (uint16_t) (str[bit / 8] | (bit / 8 + 1 < sl ? str[bit / 8 + 1] << 8 : 0));
            char ch = (char) ((w >> (bit % 8)) & 0x7F);
            if (ch == 0x0D || (c == nc - 1 && ch == 0))
                break;
            req[k++] = ch;
        }
    }
    vn_trace(n, 'W', (const uint8_t *) req, k > 14 ? 14 : k);
    n->ss_ti = (uint8_t) ((m[0] & 0xF0) ^ 0x80);
    n->ss_inv = inv;
    if (!n->box.bridge) {
        vn_ss_done(n, 0, 0);
        return;
    }
    n->box.ua_ack = n->box.ua_seq;                          /* drop a late answer to an older request */
    memcpy(n->box.uq, req, k);
    n->box.uq_len = (uint8_t) k;
    n->box.uq_seq = (uint8_t) (n->box.uq_seq + 1);          /* last: the bridge takes it from here */
    n->ss_wait = true;
    n->ss_t = n->clk;
}

/* vn_poll: the relay's USSD answer, or give up after VN_SS_WAIT */
static void vn_ss_poll(VNet *n) {
    VnBox *b = &n->box;
    if (!n->ss_wait) {
        b->ua_ack = b->ua_seq;
        return;
    }
    if (!n->active) {
        n->ss_wait = false;
        return;
    }
    if (b->ua_seq != b->ua_ack) {
        uint8_t a[VNB_USSD_A];
        size_t na = b->ua_len <= VNB_USSD_A ? b->ua_len : VNB_USSD_A;
        memcpy(a, b->ua, na);
        b->ua_ack = b->ua_seq;
        vn_ss_done(n, a, na);
    } else if ((int32_t) (n->clk - n->ss_t) > VN_SS_WAIT) {
        vn_ss_done(n, 0, 0);
    }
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
    if (n->sms_pending || n->cc != CC_NULL || b->mt_seq == b->mt_ack || !n->mi[0])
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
