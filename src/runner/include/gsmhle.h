/* gsmhle.h — EL71_GSM=hle: RR/L2/L1 are not run, a host RR answers the stack at the RR SAP (docs/GSM-HLE.md).
 * src/gsm/gsmhle.c (message plumbing), src/gsm/gsmrr.c (host RR + L3 network), src/gsm/gbstrace.c (PostMsg hook). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
/* runner-bound slots (no hle.tsv rows): OS-tick L1 call and H_GSMFRM entry in this mode */
#define GSMHLE_SLOT_TICK 470
#define GSMHLE_SLOT_HISR 471
bool gsmhle_on(void);
bool gsmhle_is_replaced(unsigned cepid);
bool gsmhle_post(uint32_t msg, unsigned src, unsigned dst);        /* PostMsg hook: true = taken */
void gsmhle_send(uint16_t src, uint16_t dst, uint16_t id, unsigned prio, uint32_t w0, uint32_t w1, uint32_t w2);
void gsmhle_stats(int lvl);
/* gsmrr.c */
void gsmrr_rx(unsigned src, unsigned dst, unsigned id, unsigned len, const uint32_t w[3]);  /* to RR/L2/L1 */
void gsmrr_observe(uint32_t msg, unsigned src, unsigned dst);       /* any other message (thread F) */
void gsmrr_tick(void);                                              /* OS tick, IRQ context: keep it cheap */
void gsmrr_sim_power_on(void);                                      /* dev/simdd.c, before the card is read */
void gsmrr_lai(uint8_t lai[5]);
/* gsmnet.c: vnet.inc L3 network + modem bridge for this mode */
void gsmnet_init(unsigned mcc, unsigned mnc, unsigned mnc_len);
void gsmnet_channel_start(void);
void gsmnet_channel_end(void);
void gsmnet_tch_start(void);
bool gsmnet_active(void);
bool gsmnet_in_call(void);
void gsmnet_l3_up(unsigned sapi, const uint8_t *m, unsigned len);
bool gsmnet_take_dl(uint8_t *m, unsigned *len, unsigned *sapi);
bool gsmnet_paging(void);
void gsmnet_poll(void);
void gsmrr_uplink(unsigned kind, unsigned sapi, const uint8_t *m, unsigned len);   /* DL request hook (gsmhle.c) */
bool gsmnet_mi(uint8_t mi[9]);
void gsmrr_l2_other(unsigned kind, unsigned sapi);
uint16_t gsmrr_cc_cepid(uint8_t octet0);
typedef struct { bool init; int shown, cand, held, unreg; } gsmrr_sig_t;
int gsmrr_sig_step(gsmrr_sig_t *s, bool up, bool reg, int dbm, int bars);   /* bars EL71 shows, 1/s */
