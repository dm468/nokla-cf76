/* gps.h — GPS for EL71 ELFs (runner services 0x800, protocol rsvc_proto.h; src/dev/gps.c over QMI LOC). */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rsvc_proto.h"

/* rsvc entry (thread F) */
int32_t rsvc_gps_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3);
bool rsvc_gps_available(void);         /* the modem's QMI LOC service exists (looked up once) */
void rsvc_gps_fini(void);              /* EL71 exit: stop the engine */
/* dev/pm.c, thread F: EL71 idle (true, called BEFORE the session wakelock is released) / busy again (false).
 * Idle stops the GNSS engine of an open session (PAUSED); busy starts it again. */
void gps_pm_idle(bool idle);

/* QMI LOC indication parsers (pure; p/n = the TLVs after the 7-byte QMI header) */
int gps_parse_position(const uint8_t *p, size_t n, rsvc_gps_t *f, uint16_t *used, int *nused);
int gps_parse_sv_info(const uint8_t *p, size_t n, rsvc_gps_sat_t *out, int max);

/* unit tests: fake transport (no socket / thread), feed whole QMI messages (header included) */
void gps_test_mode(bool on);
void gps_test_feed(const uint8_t *msg, size_t n, uint64_t now);
void gps_test_tick(uint64_t now);
int gps_test_sent(uint16_t *out, int max);    /* LOC message ids sent since the last call */
uint16_t gps_test_start_txn(void);
int gps_test_engine(void);                    /* 0 stopped, 1 start sent, 2 running */
