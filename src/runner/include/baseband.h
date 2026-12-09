/* baseband.h — stage-1 stubs for the GSM baseband and the card slots (M1-T6b, DESIGN §5 rows dsp, sim/mmc;
 * research/E-dsp-gsm-java.md §2, §3, §8):
 *   dev/baseband.c  DSP F6000000 (passive "DSP that accepts everything and finds nothing": COM_STATUS always 0,
 *                   ROM mask ID 0x0801 in shared RAM word 0, boot records swallowed up to BRANCH, runtime commands
 *                   acknowledged with -cmd in the pipe word, no DSP->ARM interrupts), GPRSCU F6200000 and
 *                   AFC F6300000 (register files, nothing computed), TPU F6400000 *fallback* (register file +
 *                   RAM F6401000.. ignored-but-stored, COUNTER F6400034 = tpu_qbit()).
 *                   The TPU fallback is only mapped if no other model (M1-T5 timers) registered F6400000 /
 *                   F6401000 first: the T5 TPU model should register at prio < 150 and return tpu_qbit() for
 *                   TPU_COUNTER reads (DESIGN §1: "F6400034 (qbit) returns a small number").
 *   dev/cards.c     SIM F1300000: interface without a card (nothing ever answers, no ATR; TX completes, T=0
 *                   headers end in a character-timer timeout; IRQ 22-24 via SRB); MMCI F7300000 (CLC/ID wrapper)
 *                   + MCI PL180 F7301000 without a card (every command with response -> CmdTimeOut, without ->
 *                   CmdSent; IRQ 148).  Card detect MMC_CD (GPIO 77) = 0 comes from dev/gpio.c.
 * Thread F only. */
#pragma once
#include "el71.h"

/* TPU quarter-bit counter value for TPU_COUNTER (F6400034) reads: small (< 0x400, the l1bbc frame handler
 * A0984EE0 SExits above 0x876) and moving (+1 per read, wraps) so that polling loops on it terminate. */
uint32_t tpu_qbit(void);

/* DSP stub statistics (dumped at exit with -v, used by tests) */
typedef struct dsp_stats {
    unsigned boot_records;      /* records written through F600001C while booting (incl. the BRANCH) */
    unsigned boot_words;        /* PLOAD/DLOAD payload words */
    unsigned boot_types[6];     /* PLOAD, DLOAD, BRANCH, PREAD, DREAD, FAST */
    unsigned boots;             /* completed boot streams (BRANCH seen) */
    unsigned cmds[3];           /* runtime commands acknowledged per pipe */
    unsigned rejected;          /* runtime commands answered with 0 (unknown / not supported by ROM 0801) */
    uint16_t last_cmd[3];
    bool booted;
} dsp_stats_t;
const dsp_stats_t *dsp_get_stats(void);
void dsp_rearm_boot(void);      /* DSP reset seen elsewhere: publish the mask ID again, expect a new boot stream */

#define DSP_ROM_MASK_ID 0x0801  /* PMB8876 ROM mask, stream A0C83C18 in table A0C6B574 */

/* dev/tpu.c: host-side `SRCi |= bits` exactly as a guest read-modify-write (tick hook prologue, M2-T2) */
void tpu_src_or(int i, uint32_t bits);

/* dev/dsp_audio.c (sound): PCM buffer flags set by the ARM (COM_SET bits 3..15), COM_STATUS bits we hold, and a
 * look at every accepted runtime command of pipes 1/2 (par = the words after the command word) */
void dsp_audio_com_set(uint32_t bits);
uint32_t dsp_audio_status(void);
void dsp_audio_fatal_dump(int lvl);   /* at a guest STOP: AuMa handle lists + MIDI players (dev/dsp_audio.c) */
void dsp_audio_com_clear(uint32_t bits);   /* COM_CLEAR from the ARM (DSP->ARM buffer flags, AMR recorder) */
void dsp_audio_cmd(int pipe, int16_t cmd, const uint16_t *par);
void dsp_audio_click(void);   /* PASIC key-click generator triggered (dev/pmic.c: reg 0x42 bit 3 written) */
/* volume model (dev/dsp_audio.c): PASIC loudspeaker amp regs 0x50/0x53 -> gain Q15 (0 = muted, -1 = the amp is not
 * at a loudspeaker level, e.g. 0x99 / 0x39 / bit 7 clear); OBS volume step 0..15 (DSP cmd 40 level - 1) -> gain Q15 */
int dsp_audio_amp_gain(uint8_t r50, uint8_t r53);
unsigned dsp_audio_step_gain(int step);
/* Java volume on the Nokia volume keys (dev/dsp_audio.c): the top CSM is the Java application; a firmware gain (Q15)
 * with the trim applied while Java is in front (any thread); the trim in dB (-99 = muted); the input filter */
bool dsp_audio_java_front(void);
unsigned dsp_audio_java_trim(unsigned gain);
int dsp_audio_java_trim_db(void);
int dsp_audio_volkey(int code, int down);

/* dev/dsp_lle.c: optional DSP low-level emulation (--dsp=lle, --dsp-wav PREFIX); baseband.c delegates the DSP
 * register page to it and shares its RAM alias */
extern const char *dsp_mode_opt, *dsp_wav_opt;
bool dsp_lle_enabled(void);
int dsp_lle_start(uint16_t *shm);
uint32_t dsp_lle_read(void *o, uint32_t off, unsigned size);
void dsp_lle_write(void *o, uint32_t off, uint32_t val, unsigned size);
