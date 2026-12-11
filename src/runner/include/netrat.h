/* netrat.h — network data type in EL71's status bar, following the Nokia modem (src/gsm/netrat.c).
 * G / E: the firmware's own GPRS/EDGE signal icon, fed through its GPRS API process (GAPI 40BD msg 0x25);
 * 3G / 4G: the same icon with the firmware's "GPRS" pictures relabelled "3G"/"4G" (dynamic picture ids, RAM tables). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* one shown data type per second from the modem's (MODEM_DATA_*): a change is shown once it has held
 * NETRAT_HOLD_S updates (longer than the modem poll, so two polls must agree) */
#define NETRAT_HOLD_S 6
typedef struct { bool init; int shown, cand, held; } netrat_filter_t;
int netrat_filter_step(netrat_filter_t *f, int data);

void netrat_tick(void);          /* gsmrr.c, once a second (OS tick, IRQ context) */
bool netrat_enabled(void);       /* EL71_NETICON (default 1) */
