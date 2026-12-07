/* dev/midi_synth.c — host MIDI synthesizer for the stub DSP path (dev/dsp_audio.c): plays the SMF the EL71 MIDI
 * player is playing with TinySoundFont (third_party/tinysoundfont, MIT) and a General MIDI SoundFont
 * (third_party/soundfont/TimGM6mb.sf2, GPL-2; phone: /data/local/el71n/TimGM6mb.sf2, or $EL71_SF2).
 * The firmware's own synthesis (ARM sequencer -> DSP wavetable voices) is not reproduced: same notes and timing,
 * other instrument sounds.  Thread F only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <limits.h>
#include "log.h"
#include "midi_synth.h"

#define TSF_IMPLEMENTATION
#include "../../third_party/tinysoundfont/tsf.h"
#define TML_IMPLEMENTATION
#define TML_NO_STDIO
#include "../../third_party/tinysoundfont/tml.h"

#define MS_RATE 32000
#define MS_STEP 64                      /* frames between event checks (2 ms) */
#define MS_GAIN_DB -8.0f                /* TimGM6mb at 0 dB clips with three channels at velocity 100 */

static struct {
    tsf *sf;
    bool sf_failed;
    tml_message *song, *cur;
    uint8_t *smf;
    size_t smf_len;
    uint32_t smf_hash;
    double t_ms;                        /* song time rendered so far */
    unsigned length_ms;
} ms;

static uint32_t hash32(const uint8_t *p, size_t n)
{
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

static bool load_font(void)
{
    if (ms.sf) return true;
    if (ms.sf_failed) return false;
    char exe[PATH_MAX], cand[4][PATH_MAX + 64];
    int n = 0;
    const char *e = getenv("EL71_SF2");
    if (e) snprintf(cand[n++], sizeof cand[0], "%s", e);
    ssize_t k = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (k > 0) {
        exe[k] = 0;
        char *sl = strrchr(exe, '/');
        if (sl) *sl = 0;
        snprintf(cand[n++], sizeof cand[0], "%s/TimGM6mb.sf2", exe);
        snprintf(cand[n++], sizeof cand[0], "%s/third_party/soundfont/TimGM6mb.sf2", exe);
    }
    snprintf(cand[n++], sizeof cand[0], "/data/local/el71n/TimGM6mb.sf2");
    for (int i = 0; i < n && !ms.sf; i++) {
        if (access(cand[i], R_OK) != 0) continue;
        ms.sf = tsf_load_filename(cand[i]);
        if (ms.sf) LOGI("midi", "SoundFont %s: %d presets", cand[i], tsf_get_presetcount(ms.sf));
    }
    if (!ms.sf) {
        ms.sf_failed = true;
        LOGW("midi", "no SoundFont (TimGM6mb.sf2 next to el71run, in /data/local/el71n or $EL71_SF2): MIDI stays silent");
        return false;
    }
    tsf_set_output(ms.sf, TSF_STEREO_INTERLEAVED, MS_RATE, MS_GAIN_DB);
    tsf_set_max_voices(ms.sf, 48);
    return true;
}

static void rewind_song(void)
{
    tsf_reset(ms.sf);
    for (int c = 0; c < 16; c++) {
        tsf_channel_set_bank_preset(ms.sf, c, c == 9 ? 128 : 0, 0);
        tsf_channel_set_pitchwheel(ms.sf, c, 8192);
    }
    ms.cur = ms.song;
    ms.t_ms = 0;
}

static void apply(const tml_message *m, bool notes)
{
    switch (m->type) {
    case TML_PROGRAM_CHANGE: tsf_channel_set_presetnumber(ms.sf, m->channel, m->program, m->channel == 9); break;
    case TML_NOTE_ON:
        if (notes) tsf_channel_note_on(ms.sf, m->channel, m->key, m->velocity / 127.0f);
        break;
    case TML_NOTE_OFF: if (notes) tsf_channel_note_off(ms.sf, m->channel, m->key); break;
    case TML_PITCH_BEND: tsf_channel_set_pitchwheel(ms.sf, m->channel, m->pitch_bend); break;
    case TML_CONTROL_CHANGE: tsf_channel_midi_control(ms.sf, m->channel, m->control, m->control_value); break;
    }
}

int midi_synth_rate(void) { return MS_RATE; }

int midi_synth_load(const uint8_t *smf, size_t len)
{
    if (!load_font()) return -1;
    uint32_t h = hash32(smf, len);
    if (ms.song && ms.smf_len == len && ms.smf_hash == h) return 0;   /* same song (resume / replay) */
    tml_free(ms.song);
    free(ms.smf);
    ms.song = ms.cur = NULL;
    ms.smf = malloc(len);
    if (!ms.smf) return -1;
    memcpy(ms.smf, smf, len);
    ms.smf_len = len;
    ms.smf_hash = h;
    ms.song = tml_load_memory(ms.smf, (int)len);
    if (!ms.song) {
        LOGW("midi", "SMF of %zu bytes not parsed (%02x %02x %02x %02x)", len, smf[0], smf[1], smf[2], smf[3]);
        return -1;
    }
    unsigned first = 0, total = 0;
    int channels = 0, programs = 0, notes = 0;
    tml_get_info(ms.song, &channels, &programs, &notes, &first, &total);
    ms.length_ms = total;
    LOGI("midi", "song: %zu bytes, %d channels, %d programs, %d notes, %.1f s", len, channels, programs, notes, total / 1000.0);
    rewind_song();
    return 0;
}

/* seek to song time `ms_pos` without sounding the notes before it */
static void seek(double ms_pos)
{
    if (ms_pos < ms.t_ms) rewind_song();
    for (int c = 0; c < 16; c++) tsf_channel_note_off_all(ms.sf, c);
    for (; ms.cur && ms.cur->time < ms_pos; ms.cur = ms.cur->next) apply(ms.cur, false);
    ms.t_ms = ms_pos;
}

/* render song time [from_ms, from_ms + frames / rate) as stereo 16-bit; a different start than the end of the last
 * call (seek, loop, restart) repositions the song first; from_ms < 0: just continue */
unsigned midi_synth_render(double from_ms, int16_t *out, unsigned frames)
{
    if (!ms.sf || !ms.song) { memset(out, 0, frames * 4u); return frames; }
    if (from_ms >= 0 && (from_ms < ms.t_ms - 0.5 || from_ms > ms.t_ms + 0.5)) seek(from_ms);
    for (unsigned done = 0; done < frames;) {
        unsigned n = frames - done < MS_STEP ? frames - done : MS_STEP;
        for (; ms.cur && ms.cur->time <= ms.t_ms; ms.cur = ms.cur->next) apply(ms.cur, true);
        tsf_render_short(ms.sf, out + done * 2, (int)n, 0);
        done += n;
        ms.t_ms += n * 1000.0 / MS_RATE;
    }
    return frames;
}

void midi_synth_stop(void)
{
    if (ms.sf) tsf_note_off_all(ms.sf);
}

int midi_synth_voices(void) { return ms.sf ? tsf_active_voice_count(ms.sf) : 0; }
