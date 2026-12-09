/* vdsp.h — virtual GSM cell at the DSP block interface (src/gsm/vdsp.c), --cell SPEC with the DSP stub:
 *   off (default) | on[,plmn=MCCMNC][,lac=N][,ci=N][,name=TEXT]
 * Without plmn= the cell takes the Nokia modem's network (--modem on) or 001-01. */
#pragma once
#include <stdint.h>
extern const char *cell_opt;
int  vdsp_start(uint16_t *shm);            /* dev/baseband.c (stub mode), shm = F6001000.. */
void vdsp_cmd(int16_t c, const uint16_t *args);   /* pipe 0 command (args = &F600100A) before the stub acks it */
uint32_t vdsp_status(void);                /* bits ORed into COM_STATUS F6000024 */
void vdsp_set_plmn(unsigned mcc, unsigned mnc, unsigned mnc_len);
void vdsp_bridge_poll(void);
void vdsp_report(void);
int  vdsp_level_for_dbm(int dbm);
