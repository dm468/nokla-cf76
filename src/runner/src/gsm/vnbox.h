/* vnbox.h - SMS bridge mailbox of the virtual cell (vnet.c): shared by the cell (L1 task, flash VKP) and the
 * bridge (smsbridge elf, MMI/helper). Address in DSP shared RAM words D:DB76 (lo) / D:DB77 (hi) = ARM 16-bit
 * reads at 0xF60026EC / 0xF60026EE; valid only when magic == VNB_MAGIC (re-read it every poll: a new cell state
 * after a DSP restart moves it). A writer fills the data first and bumps its *_seq last; the reader copies and
 * sets its *_ack = *_seq. SMS = raw SMS-SUBMIT TPDU (GSM 03.40) as the sending phone made it.
 * Calls (stage 5a): event rings up/dn at the end (offsets of the SMS part unchanged, same magic). */
#ifndef VNBOX_H
#define VNBOX_H
#include <stdint.h>

#define VNB_SMS_MAX 176
#define VNB_USSD_Q 64     /* USSD request / menu reply text (ASCII, as typed) */
#define VNB_USSD_A 364    /* USSD from the network: UCS2 big-endian bytes (<= 182 characters) */
/* (el71-native) USSD kinds: uq_kind (phone -> network), ua_kind (network -> phone) */
enum { VNB_UQ_REQ, VNB_UQ_REPLY, VNB_UQ_CANCEL };
enum { VNB_UA_FINAL, VNB_UA_MENU, VNB_UA_NOTIFY, VNB_UA_END };
#define VNB_SHM_LO ((volatile uint16_t *)0xF60026ECu)
#define VNB_SHM_HI ((volatile uint16_t *)0xF60026EEu)
#define VNB_MAGIC 0x31424E56u   /* "VNB1" */
enum { VNB_MT_NONE, VNB_MT_PAGING, VNB_MT_DELIVERED, VNB_MT_FAILED };

/* call control between the cell and the bridge (stage 5a): event rings, single writer / single reader each.
 * Writer: if (uint8_t)(w - r) < VNB_CC_N, fill e[w % VNB_CC_N], then w++. Reader: while (r != w) take e[r % N], r++.
 * up = cell -> bridge (this phone's side of the call), dn = bridge -> cell (the far end).
 * SETUP: num = called number (up) / calling number (dn); DISC: cause (GSM 04.08 cause value, e.g. 16 normal).
 * (el71-native) num: ASCII digits (0-9 * # a b c), a leading '+' = type of number international (BCD TON/NPI 0x91;
 * without it 0x81 unknown/ISDN), up to VNB_NUM_DIGITS digits (the GSM 04.08 called/calling party IE limit).
 * ALERT: cause = 1 when the far end's network gives the ring-back / announcement in band (remote alerting). */
#define VNB_CC_N 4
#define VNB_TR_N 16
#define VNB_SP_N 64             /* downlink speech ring: 64 frames = 1.28 s */
#define VNB_SP_BYTES 33         /* a GSM-FR frame in TCH/FS d-bit order (clip/build.py format) */
#define VNB_SU_N 32             /* uplink speech ring: this phone's encoded speech, 32 frames = 640 ms */
enum { VNB_CC_SETUP = 1, VNB_CC_ALERT, VNB_CC_CONNECT, VNB_CC_DISC,
       VNB_CC_DTMF_START, VNB_CC_DTMF_STOP, VNB_CC_HOLD, VNB_CC_RETRIEVE };   /* (el71-native) DTMF: num[0] = the digit (IA5), up ring only */
#define VNB_NUM_DIGITS 20
#define VNB_NUM_MAX (VNB_NUM_DIGITS + 1)   /* digits + an optional leading '+' */
typedef struct {
    uint8_t ev, cause, len;
    char num[VNB_NUM_MAX];     /* ['+'] ASCII digits, len chars (no NUL) */
} VnbCc;

/* bridge mailbox; a writer fills the data first and bumps its seq last, the reader copies and sets its ack = seq */
typedef struct {
    uint32_t magic;
    volatile uint32_t bridge;  /* bridge: != 0 while linked to the relay */
    volatile uint8_t mo_seq;   /* vnet: SMS-SUBMIT from this phone in mo[] */
    volatile uint8_t mo_ack;   /* bridge: taken */
    uint8_t mo_len;
    uint8_t mo[VNB_SMS_MAX];
    volatile uint8_t mt_seq;   /* bridge: SMS-SUBMIT from another phone in mt[], its sender in mt_oa[] */
    volatile uint8_t mt_ack;   /* vnet: taken (delivery started) */
    uint8_t mt_len;
    uint8_t mt_oa[12];         /* address field: digit count, TOA, BCD digits */
    uint8_t mt[VNB_SMS_MAX];
    volatile uint8_t mt_state; /* VNB_MT_* of the last taken one */
    uint8_t imsi[9];           /* this phone's mobile identity (LV) once known */
    uint16_t stats[4];         /* 0 MO to bridge, 1 MO refused (busy), 2 MT taken, 3 MT delivered */
    volatile uint8_t up_w, up_r, dn_w, dn_r;
    VnbCc up[VNB_CC_N];
    VnbCc dn[VNB_CC_N];
    /* trace (diagnostics for the relay log): the cell writes e[tr_w % VNB_TR_N], then tr_w++; overwrites, the
     * bridge keeps its own read index. kind: 'U' L3 from the phone, 'D' L3 to it, 'R' RACH (d[0] = ra),
     * 'A' on the TCH, 'E' channel end (d[0] = reason: 0 normal, 1 TCH silent, 2 new access over it) */
    volatile uint8_t tr_w, tr_pad[3];
    struct { uint8_t kind, len, d[14]; } tr[VNB_TR_N];
    /* speech for this phone's call from the far end (stage 5b: the PC relay plays a file): bridge writes
     * sp[sp_w % N] then sp_w++, the cell reads at 50 frames/s while a call is on a TCH (empty = silence) */
    volatile uint8_t sp_w, sp_r, sp_drop, sp_pad;   /* sp_drop: frames the bridge dropped (ring full) */
    uint8_t sp[VNB_SP_N][VNB_SP_BYTES];
    /* this phone's own speech during a call (stage 5b-2): the cell writes su[su_w % N] then su_w++, the bridge
     * sends them to the relay ('U' frames). Format = libgsm / RTP GSM-FR (0xD magic nibble + 260 bits). */
    volatile uint8_t su_w, su_r, su_pad[2];
    uint8_t su[VNB_SU_N][VNB_SP_BYTES];
    /* USSD (30_): the cell puts the phone's request into uq and bumps uq_seq, the bridge sends it to the relay ('Q')
     * and sets uq_ack; the relay's answer ('q', UCS2) goes into ua, ua_seq++ last; the cell copies it, ua_ack = ua_seq */
    volatile uint8_t uq_seq, uq_ack, ua_seq, ua_ack;
    uint8_t uq_len, uq_kind, ua_kind, us_pad;
    uint16_t ua_len;
    uint8_t uq[VNB_USSD_Q];
    uint8_t ua[VNB_USSD_A];
} VnBox;

#endif
