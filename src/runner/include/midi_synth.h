/* midi_synth.h — host MIDI synthesizer (src/dev/midi_synth.c) for the stub DSP path */
#ifndef MIDI_SYNTH_H
#define MIDI_SYNTH_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
int midi_synth_rate(void);                                   /* output rate (stereo) */
int midi_synth_load(const uint8_t *smf, size_t len);         /* 0 = ok (same song again: kept) */
unsigned midi_synth_render(double from_ms, int16_t *out, unsigned frames);
void midi_synth_stop(void);
int midi_synth_voices(void);
#endif
