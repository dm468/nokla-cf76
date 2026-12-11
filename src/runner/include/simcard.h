/* simcard.h — virtual GSM 11.11 SIM card for EL71 (src/gsm/simcard.c) and its SIM driver hooks (src/dev/simdd.c).
 *
 * The card core is qemu pmb887x-emu's hw/smartcard/gsm-sim-fs.c (GPL-2.0+), as used by gsmnet/vsim on the real
 * EL71.  The firmware's SIM device driver API (SIMDD_PowerOnCard A057966C, SIMDD_PerformCommand A0579944) is
 * answered by HLE stubs (patches/hle.tsv slots 284/285); with no card configured they run the stock driver code
 * (empty slot model in dev/cards.c).
 *
 * --sim SPEC (main.c), SPEC = "off" | "on" | comma list of key=value:
 *   imsi=modem            MCC/MNC of the Nokia's network (--modem on) + MSIN 0000000001 (the real IMSI stays out)
 *   imsi=15 digits        default 999990000000001 (MCC 999 MNC 99: no real network; NOT 001-01, the firmware treats
 *                         that as a test SIM and power-off stalls: gsmnet vsim, ghidra-el71/gsm-virtual-l1.txt §26)
 *   mnclen=2|3            default 2
 *   iccid=up to 20 digits default 98881201000000000020 (qemu card)
 *   msisdn=digits         own number shown by EL71 (default none)
 *   spn=TEXT              service provider name (EF SPN, default none)
 *   pin=4..8 digits       enable CHV1 with this PIN (default: PIN off)
 *   file=PATH             keep the card's writable files (contacts, SMS, LOCI, ...) in PATH across runs
 * Identity values never go to the log unmasked (simcard_mask()). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

int  simcard_configure(const char *spec);     /* 0 ok, -1 bad spec; may be called again before power-on */
bool simcard_present(void);
/* cold reset: ATR into atr (max bytes), returns its length; 0 = no card */
unsigned simcard_reset(uint8_t *atr, unsigned max);
/* one T=0 command: hdr = CLA INS P1 P2 P3, in = P3 bytes for commands that send data; out gets the response bytes
 * (*out_len).  Returns SW1SW2. */
uint16_t simcard_apdu(const uint8_t hdr[5], const uint8_t *in, uint8_t *out, unsigned *out_len);

/* identity setters for the modem bridge (call before the firmware powers the card on) */
int  simcard_set_imsi(const char *imsi, unsigned mnc_len);
int  simcard_set_spn(const char *spn);
int  simcard_set_loci(const uint8_t lai[5], uint32_t tmsi);   /* EL71_GSM=hle: "updated" in this LAI */
/* ADN record (1-based): name in GSM default alphabet / Latin-1 subset, number with optional leading '+' */
int  simcard_set_adn(unsigned rec, const char *name, const char *number);
bool simcard_wants_modem_adn(void);
int  simcard_import_adn(const uint8_t *rec, unsigned len);
unsigned simcard_adn_records(void);

const char *simcard_mask(const char *digits, char *buf, unsigned size);   /* "25503xxxxxx1234" */
void simcard_stats(unsigned *apdus, unsigned *updates);
void simcard_save(void);                      /* file=PATH: write now if dirty */
void simdd_report(void);                      /* dev/simdd.c: stats to the log + save (cards_fini) */
bool simcard_wants_modem_plmn(void);
