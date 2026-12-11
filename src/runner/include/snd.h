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
 * Producers: thread F (stub sources) and the DSP LLE thread (its outputs); thread "snd": mixer + device writes. */
#pragma once
#include "el71.h"

#define SND_RATE 48000

extern const char *snd_opt;                 /* --snd */

/* mixer sources (snd.c): one SPSC ring each, one producer thread per source, mixed by thread "snd" */
enum { SND_CH_MAIN, SND_CH_LLE2, SND_CH_PCM0, SND_CH_PCM1, SND_CH_PCM2, SND_CH_ADPCM, SND_CH_MIDI, SND_CH_AMR,
       SND_CH_TONE, SND_CH_CLICK,
       SND_CH_ELF,                          /* an ELF's own PCM (dev/pcmout.c, include/pcmo_proto.h) */
       SND_NCH };

void snd_start(void);                       /* once, from the DSP model (lazy; any thread) */
/* frames of interleaved S16 (ch 1 or 2) at rate -> source c's ring (resampled to 48 kHz stereo), gain Q15 */
void snd_push_ch(int c, const int16_t *pcm, unsigned frames, unsigned ch, unsigned rate, unsigned gain_q15);
void snd_push(const int16_t *pcm, unsigned frames, unsigned ch, unsigned rate, unsigned gain_q15);   /* SND_CH_MAIN */
unsigned snd_fill_ch(int c);                /* 48 kHz frames waiting in source c's ring */
unsigned snd_fill_frames(void);             /* the fullest source ring */
unsigned snd_ring_frames(void);            /* capacity of a source ring (48 kHz frames) */
void snd_ch_counters(int c, uint64_t *dropped, uint64_t *dry);   /* frames dropped (ring full), times run dry */
bool snd_running(void);                     /* started with a real sink (alsa / file / wav), not null */
unsigned snd_lead_us(void);                 /* fixed latency behind the rings (mixer lead + one period) */
void snd_log_stats(void);                   /* per-source counters (info log) */
void snd_flush_hint(void);
void snd_keep_open(bool on);                /* call voice path up: do not close an open ALSA device on silence */                  /* stream ended: let the sink go idle after draining */

/* the mix as it leaves the mixer (thread snd, 20 ms periods of 48 kHz stereo; before the master volume): the
 * overlay's screen recorder.  NULL = none.  Master volume Q15 (32768 = unity, 0 = mute) on top of everything. */
typedef void (*snd_tap_fn)(const int16_t *buf, unsigned frames);
void snd_set_tap(snd_tap_fn fn);
void snd_set_master_q15(int g);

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
