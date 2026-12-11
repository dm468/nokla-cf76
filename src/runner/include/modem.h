/* modem.h — bridge to the Nokia 2780's own cellular modem (src/gsm/modem.c), --modem SPEC.
 *
 * Transport: QMI over the Qualcomm IPC router (AF_MSM_IPC = 27, kernel 4.9 msm), the same way qcrild talks to the
 * modem; KaiOS's qcrild keeps running in EL71 mode (only b2g/composer are stopped), we are one more QMI client.
 * The AT channels (/dev/smd*, /dev/at_mdm0) do not answer on this phone (probed 2026-12-09).
 * Services (node 0): DMS 0x02, NAS 0x03, WMS 0x05, VOICE 0x09, UIM 0x0B, PBM 0x0C.
 *
 * SPEC: off (default) | on[,calls][,sms][,poll=SECONDS]
 *   on     read-only: SIM/registration/operator/signal polling + call/SMS indications (nothing is sent to the network)
 *   calls  allow modem_dial/hangup/dtmf and the call audio route (real calls: only with the user's OK)
 *   answer also allow modem_answer (answering incoming calls: separate user OK)
 *   sms    allow modem_sms_send / MT SMS acknowledge
 * Not on the phone (PC / qemu-arm): the socket fails, the bridge logs once and stays down. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

extern const char *modem_opt;

enum { MODEM_SIM_UNKNOWN, MODEM_SIM_ABSENT, MODEM_SIM_PIN, MODEM_SIM_PUK, MODEM_SIM_READY, MODEM_SIM_ERROR };
/* data registration type, from NAS GET_SERVING_SYSTEM: no PS attach -> NONE; else by the serving radio interface
 * (LTE -> 4G, UMTS/TD-SCDMA -> 3G, GSM -> E if the cell's data capabilities list EDGE, else G), the data
 * capability list when no radio interface is given */
enum { MODEM_DATA_NONE, MODEM_DATA_G, MODEM_DATA_E, MODEM_DATA_3G, MODEM_DATA_4G };
int qmi_data_type(int ps_attach, const uint8_t *rif, unsigned n_rif, const uint8_t *caps, unsigned n_caps);
enum { MODEM_REG_NONE, MODEM_REG_HOME, MODEM_REG_SEARCHING, MODEM_REG_DENIED, MODEM_REG_UNKNOWN, MODEM_REG_ROAMING };

typedef struct modem_status {
    bool up;                  /* QMI services found */
    int sim;                  /* MODEM_SIM_* */
    int pin_retries;
    int reg;                  /* MODEM_REG_* (CS domain) */
    int rat;                  /* QMI radio interface: 4 GSM, 5 UMTS, 8 LTE, 0 none */
    int ps;                   /* QMI ps_attach_state: 0 unknown, 1 attached, 2 detached */
    int data;                 /* MODEM_DATA_*: data registration type (status-bar icon, src/gsm/netrat.c) */
    unsigned mcc, mnc, mnc_len;
    char spn[33];             /* operator names (NAS GET_PLMN_NAME, GSM default alphabet/ASCII only) */
    char short_name[33], long_name[33];
    int rssi_dbm;             /* 0 = unknown */
    int bars;                 /* 0..5 */
    char imsi[16], iccid[21]; /* empty until the SIM is unlocked; never logged unmasked */
} modem_status_t;

enum {                         /* QMI VOICE call_state */
    MC_ORIGINATING = 1, MC_INCOMING = 2, MC_CONVERSATION = 3, MC_CC_IN_PROGRESS = 4, MC_ALERTING = 5,
    MC_HOLD = 6, MC_WAITING = 7, MC_DISCONNECTING = 8, MC_END = 9, MC_SETUP = 10,
};
typedef struct modem_call {
    uint8_t id, state, type, dir;   /* dir 1 = MO, 2 = MT */
    char number[33];                /* remote party (may be empty: withheld) */
    uint8_t pi;                     /* presentation indicator: 0 allowed, 1 restricted, 2 unavailable */
    uint16_t end_reason;            /* QMI call end reason of an ending call (0 = none given) */
    uint8_t alerting;               /* QMI alerting type + 1: 0 not given, 1 local (the phone makes the ring-back),
                                       2 remote (ring-back / announcement from the network, in band) */
} modem_call_t;

/* QMI VOICE call end reason -> GSM 04.08 CC cause for EL71's DISCONNECT, *name = its name (for the log) */
unsigned qmi_end_reason_cause(unsigned reason, const char **name);

enum { ME_STATUS = 1, ME_CALLS, ME_SMS, ME_USSD };
/* ME_USSD kinds (same numbers as vnbox.h VNB_UA_*): the session's final answer, a menu (network waits for the
 * user's answer: modem_ussd_answer), a notification, the end (network release / failure, no text) */
enum { MU_FINAL, MU_MENU, MU_NOTIFY, MU_END };
typedef struct modem_event {
    int kind;
    int ncalls;
    modem_call_t calls[4];
    uint8_t pdu[255];               /* ME_SMS: GSM 03.40 SMS-DELIVER with SMSC address in front */
    unsigned pdu_len;
    uint32_t sms_tid;               /* ME_SMS: transfer-route transaction id for modem_sms_ack */
    bool sms_ack_needed;
    bool sms_ims;                   /* ME_SMS: came over IMS */
    bool sms_smsc;                  /* ME_SMS: pdu starts with the SMSC address (RAW_READ); transfer route: TPDU only */
    uint8_t ussd_kind;              /* ME_USSD: MU_* */
    unsigned ussd_len;              /* ME_USSD: characters in ussd[] */
    uint16_t ussd[182];             /* ME_USSD: text, UTF-16 */
} modem_event_t;

void modem_get_status(modem_status_t *out);
int qmi_parse_sig_info(const uint8_t *p, size_t n, modem_status_t *s);   /* NAS 0x4F (tests) */
/* pop one event (status change / call list change / incoming SMS); false = none */
bool modem_poll_event(modem_event_t *ev);

/* call control: -1 unless --modem ...,calls.  Return 0 when the modem accepted the request. */
int modem_dial(const char *number, uint8_t *call_id);
int modem_answer(uint8_t call_id);
int modem_hangup(uint8_t call_id);      /* also rejects an incoming call */
int modem_dtmf(uint8_t call_id, char digit, bool start);
int modem_hold(bool hold);
/* read-only copy of the real SIM's ADN records (UIM READ_RECORD), cb per record; returns records read or -1 */
int modem_read_adn(int (*cb)(const uint8_t *rec, unsigned len, void *o), void *o, unsigned max);              /* hold / retrieve the one call (MANAGE_CALLS) */
/* SMS: -1 unless --modem ...,sms.  pdu = SMSC address (len byte first, 00 = default) + SMS-SUBMIT TPDU */
int modem_sms_send(const uint8_t *pdu, unsigned len);
/* same, with the outcome: *mr = TP message reference given by the network, *rp_cause = RP cause (0 = none) of a
 * failure; returns 0 ok, -1 refused locally, -2 rejected by the modem/network */
int modem_sms_send_ex(const uint8_t *pdu, unsigned len, unsigned *mr, unsigned *rp_cause);
/* MT SMS of a transfer-route event: acknowledge to the network (WMS SEND_ACK) once EL71 took it (ok) or not */
/* USSD (QMI VOICE): -1 unless --modem ...,ussd (and the code in ussd=CODE[:CODE] when given).  Asynchronous: the
 * network's turns come as ME_USSD events. */
int modem_ussd_orig(const char *s, unsigned n);
int modem_ussd_answer(const char *s, unsigned n);
int modem_ussd_cancel(void);
/* text of a USSD response/indication: UTF-16 TLV ({n, u16 LE[n]}) if any, else the USS info TLV uss_tlv
 * ({dcs 1 ASCII / 2 8-bit / 3 UCS2, len, data}); returns characters, -1 = none */
int qmi_ussd_text(const uint8_t *p, size_t n, uint8_t uss_tlv, uint16_t *out, unsigned max);
int sms_tpdu_is_deliver(const uint8_t *t, unsigned len);
int modem_sms_ack(uint32_t tid, bool ok, unsigned rp_cause);

/* call audio through the Nokia's own voice path (src/gsm/voicepath.c, tools/phone/voice.sh); the bridge switches it
 * on while a call it may control (--modem ...,calls) is up */
void modem_voice_path(bool on);
void modem_voice_path_wait_off(int ms);   /* runner exit: block until call audio is really off */

/* ---- QMI message helpers (pure functions, unit-tested in tests/test_modem.c) ---- */
const uint8_t *qmi_tlv(const uint8_t *p, size_t n, uint8_t type, unsigned *len);
int  qmi_result(const uint8_t *p, size_t n);                 /* 0 ok, else QMI error code, -1 malformed */
unsigned qmi_put_tlv(uint8_t *p, uint8_t type, const void *v, unsigned len);
void qmi_parse_serving_system(const uint8_t *p, size_t n, modem_status_t *s);
void qmi_parse_plmn_name(const uint8_t *p, size_t n, modem_status_t *s);
void qmi_parse_card_status(const uint8_t *p, size_t n, modem_status_t *s);
/* call list: info_tlv {n, {id, state, type, dir, mode, mpty, als}}, num_tlv {n, {id, pi, len, number}}, and the
 * alerting type at num_tlv + 2 {n, {id, type}} (indication 0x01/0x10/0x12, GET_ALL_CALL_INFO 0x10/0x11/0x13) */
int  qmi_parse_calls(const uint8_t *p, size_t n, uint8_t info_tlv, uint8_t num_tlv, modem_call_t *c, int max);
int  qmi_parse_mt_sms(const uint8_t *p, size_t n, uint32_t *tid, uint8_t *ack_needed, uint8_t *pdu, unsigned *len);
int  modem_bars(int rssi_dbm);
void modem_imsi_from_ef(const uint8_t *ef, unsigned n, char *out);   /* EF IMSI -> digits */
