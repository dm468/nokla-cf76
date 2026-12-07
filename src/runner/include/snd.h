/* snd.h — EL71 sound on the host (sound task, 2026-12-06).
 *
 * Path: firmware PcmPlayer (group 0x50, players A8F02554 + i*0xAB0) copies each block into its DSP buffer and
 * sets the buffer flag (COM_SET bit 8..14).  dev/dsp_audio.c plays the DSP: it takes the block out of the DSP
 * buffer, hands it to the host sink (src/snd.c) and, when the sink has room, "consumes" the buffer: clears the
 * flag and raises the DSP interrupt whose HISR callbacks make the player stage the next block.
 * The sink resamples to 48 kHz stereo S16 and writes it with raw ALSA ioctls (tinyalsa-like) to a PCM device
 * (phone: /dev/snd/pcmC0D0p, routes set by tools/phone/snd.sh), or to a raw file (PC tests), or nowhere.
 *
 *   --snd SPEC   SPEC = alsa[:/dev/snd/pcmC0D0p] | file:PATH (raw s16le stereo 48 kHz) | wav:PATH (the same as
 *                a WAV file, real-time paced: underruns are silence as on a device) | null
 *                default: no --snd = null sink (paced in real time, tests/PC)
 * Thread F: snd_push(); thread "snd": device writes. */
#pragma once
#include "el71.h"

#define SND_RATE 48000

extern const char *snd_opt;                 /* --snd */

void snd_start(void);                       /* once, from the DSP model (lazy) */
/* frames of interleaved S16 (ch 1 or 2) at rate -> ring (resampled to 48 kHz stereo), gain Q15 */
void snd_push(const int16_t *pcm, unsigned frames, unsigned ch, unsigned rate, unsigned gain_q15);
unsigned snd_fill_frames(void);             /* 48 kHz frames waiting in the ring (+ in the device) */
void snd_flush_hint(void);                  /* stream ended: let the sink go idle after draining */

typedef struct snd_stats {
    uint64_t pushed, written, silence, dropped;  /* 48 kHz frames */
    unsigned xruns, opens, errors;
    unsigned dev_rate, dev_ch, period, periods;
    int open_err;
} snd_stats_t;
const snd_stats_t *snd_get_stats(void);

/* mic.c: --mic alsa[:DEV] | file:PATH | none — EL71 microphone (AFE ADC, --dsp=lle only), see src/mic.c */
extern const char *mic_opt;
void mic_init(void);
void mic_afe_state(unsigned rate);          /* DSP thread: AFE transmit (ADC) on at rate Hz / 0 = off */
int mic_file_next(int16_t *v);              /* DSP thread: --mic file: sample (1) or 0 */
size_t pmb887x_afe_mic_pop(int16_t *out, size_t count);   /* live microphone samples (ADC rate) */
size_t pmb887x_afe_mic_fill(void);
