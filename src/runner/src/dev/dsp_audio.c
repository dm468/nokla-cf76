/* dev/dsp_audio.c — the stub DSP's audio engine: every sound the firmware asks for, played by the host (2026-12-09).
 *
 * One engine: all firmware sound requests come in here (DSP buffer flags COM_SET for the PcmPlayers / ADPCM / MIDI /
 * AMR players, DSP commands for the tone generator, the PASIC key click from dev/pmic.c), are turned into 16-bit PCM
 * and leave through ONE output function, out(): one volume model (src_gain: PASIC speaker amp code for media,
 * ringtones and Java, DSP voiceband level for AMR and tones), one mixer (src/snd.c: a ring per source, summed at 48 kHz),
 * one clock (the mixer's, which runs just in time on the device clock; the players are paced against their own
 * source's fill, see pace()).  MIDI is one source: SMF rendered by the TinySoundFont synth (dev/midi_synth.c).
 *
 * Firmware side (fwsrc decomp, a2dp-fw/pcmtap research, ghidra-el71/a2dp.txt):
 *   PcmPlayer players A8F02554 + i*0xAB0 (pid 0x5000+i): +0 pid, +0x28 DSP buffer (ARM address in the DSP shared
 *   RAM), +0x3C words per block (0x280), +0x40 rate, +0x44 channels, +0x70/+0x7C stop flags, +0xAA4 = 1: uses the
 *   buffer flag, +0xAAC = flag number (COM bit 8..14).
 *   FUN_a06e47fe (request): if COM_STATUS bit `flag` == 0: copy block -> DSP buffer, stage the next one,
 *   FUN_a0985f34(flag) = COM_SET 1<<flag ("buffer full").
 *   The DSP plays the buffer, clears the bit and raises a DSP interrupt (SCU DSP_SRC0/1/3 = VIC 57/58/60); its
 *   HISR (A04B3A48 / A04B3ABA / A04B3A82) calls every callback registered in table A8D86334 / A8D861CC /
 *   A8D86280 (15 x {u16 cepid[2], u32 fn[2]}, FUN_a04b3ba6 type 2/0/1), which makes the player request again.
 * Host side: COM_SET flag -> copy the block out of the DSP buffer to the sink right away; when the sink has room
 * (ring fill below the target) clear the flag and raise the interrupt of the table that holds the player's
 * callback -> the next block comes.  Thread F only (trap + htimer callbacks). */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "el71.h"
#include "dev.h"
#include "log.h"
#include "mem.h"
#include "timers.h"
#include "sysregs.h"
#include "baseband.h"
#include "snd.h"
#include "decode.h"
#include "midi_synth.h"
#include "input.h"
#include "../../third_party/opencore-amrnb/amrnb/interf_dec.h"
#include "../../third_party/opencore-amrnb/amrnb/interf_enc.h"

#define PLAYER_BASE 0xA8F02554u
#define PLAYER_SIZE 0xAB0u
#define NPLAYERS 3
#define CB_TAB0 0xA8D861CCu          /* type 0 -> DSP_SRC1 (VIC 58), HISR A04B3ABA */
#define CB_TAB1 (CB_TAB0 + 0xB4u)    /* type 1 -> DSP_SRC3 (VIC 60), HISR A04B3A82 */
#define CB_TAB2 0xA8D86334u          /* type 2 -> DSP_SRC0 (VIC 57), HISR A04B3A48 */
#define TARGET_FRAMES (SND_RATE * 60 / 1000)   /* keep ~60 ms in the host ring */

static const uint32_t cb_tab[3] = { CB_TAB0, CB_TAB1, CB_TAB2 };
static const unsigned cb_line[3] = { 1, 3, 0 };   /* SCU DSP_SRCn for each table */

static struct {
    uint16_t status;                 /* COM_STATUS bits 3..15 we own */
    struct { bool busy, midi; uint64_t due; int line, ch; uint32_t player; } flag[16];
    htimer_t *t;
    uint64_t blocks, frames_in, irqs, unknown_flags, late, amr_frames, amr_bad;
    int vb_level;                    /* voiceband volume (pipe 1 cmd 40: p0 0x4000 = on, p3 = level; media player 0..5, 5 = full scale, -3 dB a level) */
    unsigned last_rate, last_ch;
    bool logged_tabs;
} da;

static inline bool ram_ok(uint32_t a, unsigned n) { return a >= 0xA8000000u && a + n <= 0xA9000000u && mem_readable(a, n); }
static inline uint32_t rd32(uint32_t a) { return ram_ok(a, 4) ? *(volatile uint32_t *)(uintptr_t)a : 0; }
static inline uint16_t rd16(uint32_t a) { return ram_ok(a, 2) ? *(volatile uint16_t *)(uintptr_t)a : 0; }
static inline uint8_t rd8(uint32_t a) { return ram_ok(a, 1) ? *(volatile uint8_t *)(uintptr_t)a : 0; }

static void dump_tabs(const char *why)
{
    for (int t = 0; t < 3; t++)
        for (int e = 0; e < 15; e++) {
            uint32_t a = cb_tab[t] + (uint32_t)e * 12;
            for (int k = 0; k < 2; k++) {
                uint32_t fn = rd32(a + 4 + (uint32_t)k * 4);
                if (fn) LOGI("dspa", "%s: cb table %d (DSP_SRC%u) [%d][%d] cepid %04x fn %08x", why, t,
                             cb_line[t], e, k, rd16(a + (uint32_t)k * 2), fn);
            }
        }
}

static void arm_timer(void)
{
    uint64_t next = UINT64_MAX;
    for (int n = 0; n < 16; n++)
        if (da.flag[n].busy && da.flag[n].due < next) next = da.flag[n].due;
    if (next == UINT64_MAX) htimer_stop(da.t);
    else htimer_mod(da.t, next);
}

static void midi_trace(const char *where);
static void consume(void *opaque)
{
    midi_trace("irq");
    uint64_t now = host_now_ns();
    for (int n = 0; n < 16; n++) {
        if (!da.flag[n].busy || da.flag[n].due > now) continue;
        unsigned fill = snd_fill_ch(da.flag[n].ch);      /* this player's own mixer source (see pace()) */
        /* MIDI: the DSP takes the next event block every 20 ms whatever the host sound device does.  The firmware's
         * MIDI hand-shakes run on these interrupts (synth program download of a second player, the end/stop tail
         * A06E3AE8 counts before it reports the end to AuMa); waiting for the host sink (ALSA open/drain) stretched
         * them and left AuMa handles in its waiting lists (SExit 0x10 in AuMa_Stop, 2026-12-08). */
        if (fill > TARGET_FRAMES && !da.flag[n].midi) {   /* the sink is behind: retry when ~ the excess has played */
            da.flag[n].due = now + (uint64_t)(fill - TARGET_FRAMES) * 1000000000ull / SND_RATE + 1000000ull;
            da.late++;
            continue;
        }
        da.flag[n].busy = false;
        da.status &= (uint16_t)~(1u << n);
        if (da.flag[n].line >= 0) {
            scu_dsp_irq((unsigned)da.flag[n].line);
            da.irqs++;
        }
    }
    arm_timer();
}

/* IMA ADPCM chunks as the ADPCM player feeds the DSP (a2dp/src/core/imachunk.c): 4 chunks x 24 words,
 * [0] = word index of a WAV block header (0xFFFF none), [1] = data words, [2..] data (4 nibbles/word, low first) */
static const int16_t ima_step[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107,
    118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
    1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894,
    6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794,
    32767 };
static const int8_t ima_idx[16] = { -1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8 };
static struct { int pred, index; } ima;
static int16_t ima_nib(unsigned n)
{
    int step = ima_step[ima.index], diff = (int)(((n & 7) * 2u + 1u) * (unsigned)step >> 3);
    ima.pred += (n & 8) ? -diff : diff;
    ima.pred = ima.pred > 32767 ? 32767 : ima.pred < -32768 ? -32768 : ima.pred;
    ima.index += ima_idx[n & 15];
    ima.index = ima.index < 0 ? 0 : ima.index > 88 ? 88 : ima.index;
    return (int16_t)ima.pred;
}
static int ima_request(const uint16_t *req, int16_t *out)
{
    int n = 0;
    for (unsigned c = 0; c < 4; c++) {
        const uint16_t *ch = req + c * 24;
        unsigned hdr = ch[0], cnt = ch[1];
        if (cnt > 22 || (hdr != 0xFFFF && hdr + 1 >= cnt)) return -1;
        for (unsigned i = 0; i < cnt; i++) {
            uint16_t w = ch[2 + i];
            if (i == hdr) {
                ima.pred = (int16_t)w;
                ima.index = ch[3 + i] & 0xFF;
                if (ima.index > 88) ima.index = 88;
                out[n++] = (int16_t)ima.pred;
                i++;
                continue;
            }
            for (int k = 0; k < 4; k++) out[n++] = ima_nib((w >> (4 * k)) & 15);
        }
    }
    return n;
}
static unsigned snap_rate(unsigned r)
{
    static const unsigned rates[] = { 8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000 };
    unsigned best = rates[0];
    for (unsigned i = 0; i < ARRAY_SIZE(rates); i++)
        if ((r > rates[i] ? r - rates[i] : rates[i] - r) < (r > best ? r - best : best - r)) best = rates[i];
    return best;
}

/* the cb-table entry registered by a process of group `grp` (0x50 PcmPlayer, 0x51 ADPCM player) */
static int find_cb(uint8_t grp, uint16_t *pid, int *line)
{
    for (int t = 0; t < 3; t++)
        for (int e = 0; e < 15; e++)
            for (int k = 0; k < 2; k++) {
                uint32_t a = cb_tab[t] + (uint32_t)e * 12;
                uint16_t c = rd16(a + (uint32_t)k * 2);
                if (rd32(a + 4 + (uint32_t)k * 4) && (c >> 8) == grp) { *pid = c; *line = (int)cb_line[t]; return 0; }
            }
    return -1;
}

/* volume: the firmware sets the loudspeaker amplifier of the PASIC (PMIC D1094xx) per sound: reg 0x50 (0x53: second
 * loudspeaker path) = 0x80 | code, code 0x39 = mute, else the code of OBS volume step 1..15 (pmb887x-emu
 * bsp/unit/dsp/audio/board/siemens/el71.c SPEAKER_GAIN_CODES): 0x18 0x16 0x14 0x12 0x10 0x0E 0x0C 0x0A 0x08 0x07 .. 0x02.
 * Which step a sound gets (2026-12-09, PC runs, EL71_PMIC_LOG + EL71_DSPA_CMDLOG):
 *   ringtones, the switch-on melody, Java (MMAPI players: MIDI/WAV/...), the Volume preview: "Settings > Ringtones >
 *   Volume" 0..5 -> SoundAE_VolumeTranslationToObs A0595CC4 -> OBS step 0/1/4/8/12/15 -> PASIC 0x50 = b9 (mute) / 98 /
 *   92 / 8a / 85 / 82, DSP cmd 40 level = step + 1.  Java: jnf_mediaplayer -> Obs_Sound_SetVolumeEx(A0D68100 = that
 *   step, 0 if "Ringtones > Games" is Off (AUDIO_GAMES_TONE_SETTING; the factory state) or in a silent profile);
 *   VolumeControl.setLevel(0..100) -> convertVolume A0D681E4 -> step ceil(level x that step / 100);
 *   the media player: its own step (default 4 = 0x12), side keys +-1 step.
 * The model: the same number of dB per OBS step, SPEAKER_DB_PER_STEP, step 15 = full scale (the loudest the firmware
 * asks for): Ringtones volume 1..5 = -16.8 / -13.2 / -8.4 / -3.6 / 0 dB, media player step 4 = -13.2 dB
 * (EL71_SND_STEP_DB overrides the dB per step, EL71_SND_DB adds an offset to everything).  D1094 has no public
 * datasheet; the firmware's own spacing of the five Volume levels (1/4/8/12/15 = 3-4 steps apart) suggests even
 * steps.  Codes between the table entries are interpolated.  Until 2026-12-09 every step >= 4 was full scale (Java/
 * ringtone Volume 2..5 sounded the same) and the DSP emulation ignored the amp.  mute (0x39 / bit 7 clear) -> silence
 * (the switch-on melody is muted that way). */
#define SPEAKER_DB_PER_STEP 1.2
static double db_q15(double db)
{
    static double extra_db = 1e9;
    if (extra_db > 1e8) { const char *e = getenv("EL71_SND_DB"); extra_db = e ? atof(e) : 0; }
    double v = 32768.0 * __builtin_pow(10.0, (db + extra_db) / 20.0);
    return v > 131072 ? 131072 : v;
}
static double step_db(double step)
{
    static double u = -1;
    if (u < 0) { const char *e = getenv("EL71_SND_STEP_DB"); u = e ? atof(e) : SPEAKER_DB_PER_STEP; if (u < 0) u = 0; }
    return -(15.0 - (step > 15 ? 15 : step)) * u;
}
/* PASIC loudspeaker amp register value -> gain Q15; -1 if the amp is not set to a loudspeaker level */
static int amp_gain(uint8_t reg)
{
    unsigned c = reg & 0x3F;
    if (!(reg & 0x80) || c >= 0x19) return -1;
    double st = c <= 2 ? 15 : c <= 8 ? 17.0 - c : 8.0 - (c - 10.0) / 2.0;   /* 0x08 = 9, 0x0A = 8, 0x18 = 1 */
    return (int)db_q15(step_db(st));
}
int dsp_audio_amp_gain(uint8_t r50, uint8_t r53)
{
    int a = amp_gain(r50), b = amp_gain(r53);
    return a > b ? a : b;
}
/* OBS volume step 0..15 (DSP cmd 40 level - 1) -> gain Q15 on the same curve as the loudspeaker amp */
unsigned dsp_audio_step_gain(int st)
{
    if (st <= 0) return 0;
    return (unsigned)db_q15(step_db(st));
}
/* the media/Java/ringtone sources: the loudspeaker amp (muted, 0x39 or bit 7 clear -> silence) */
static unsigned speaker_gain(void)
{
    static int last = -2;
    uint8_t r50 = pmic_reg(0x50), r53 = pmic_reg(0x53);
    int g = dsp_audio_amp_gain(r50, r53);
    if (g != last) {
        LOGI("dspa", "volume: PASIC 50=%02x 53=%02x -> gain %d/32768 (%.1f dB)", r50, r53, g < 0 ? 0 : g,
             g > 0 ? 20 * __builtin_log10(g / 32768.0) : -99.0);
        last = g;
    }
    return g < 0 ? 0 : (unsigned)g;
}
/* the old voiceband curve, kept for the tone generator (key tones/beeps, matched to the real DSP at level >= 5):
 * level >= 5 full scale, -3 dB per level below */
static unsigned tone_gain(int level)
{
    if (level <= 1) return 0;
    return (unsigned)db_q15(level >= 5 ? 0 : (level - 5) * 3.0);
}

/* ---- Java volume on the Nokia volume keys (2026-12-09) ----
 * The firmware gives a running Java application no volume keys: in a MIDlet VOL+/VOL- change neither the PASIC amp nor
 * DSP cmd 40 and show nothing (PC runs, NY Nights).  The Java volume of the firmware is "Settings > Ringtones >
 * Volume" (AUDIO_SYSTEMVOLUME, shared with the ringtones) with "Ringtones > Games" on/off (AUDIO_GAMES_TONE_SETTING,
 * off in the factory state: Java silent), and the MIDlet's own VolumeControl.  So the runner takes the volume keys
 * while the top CSM is the Java application (CSM_root A8E90098 -> csm_q +8 -> csm.last +12 -> constr +8 == A0C5DA40,
 * builds/CSMlist.txt "Java application"; the EL71 main menu is a MIDlet with that descriptor too, so the CSM must also
 * be the CSM of a MIDlet isolate other than the menu's in the midlet manager's table; PC runs 2026-12-09) and turns
 * them into a trim on top of the firmware volume of every sound played while Java is in front: 3 dB per press,
 * -30 .. +12 dB (never above full scale: up to the loudest step the firmware has), one press below -30 dB = mute.
 * The firmware's own "off" stays off.  Kept for the whole session (the next Java start too).  EL71_JAVA_VOLKEYS=0:
 * the keys go to the firmware as before. */
#define CSM_ROOT 0xA8E90098u
#define CSM_JAVA_DESC 0xA0C5DA40u
#define MIDMGR 0xA8EBC4F8u            /* midlet manager (DAT_a0a11c80): +4 the menu's isolate, +0x14 -> CSM id[16] */
#define JTRIM_STEP_DB 3
#define JTRIM_MAX 4                  /* +12 dB */
#define JTRIM_MUTE (-11)             /* below -30 dB */
static volatile int jtrim;           /* 3-dB steps, JTRIM_MUTE..JTRIM_MAX */
static volatile int java_front;      /* the top CSM is the Java application (thread F, polled) */
static htimer_t *jfront_t;
static inline uint32_t rdg32(uint32_t a) { return mem_readable(a, 4) ? *(volatile uint32_t *)(uintptr_t)a : 0; }
bool dsp_audio_java_front(void)
{
    uint32_t q = rdg32(CSM_ROOT + 8), top = q ? rdg32(q + 12) : 0;
    if (!top || rdg32(top + 8) != CSM_JAVA_DESC) return false;
    /* the EL71 menu is a MIDlet too (MenuContainer, same CSM descriptor): the top CSM must be the CSM of a MIDlet
     * isolate other than the menu's (MidletManager_storeCsmHandleForIsolateId A0B9CFAC) */
    uint32_t id = rdg32(top + 12), tab = rdg32(MIDMGR + 0x14), menu = rdg32(MIDMGR + 4);
    if (!id || !tab) return false;
    for (uint32_t i = 0; i < 16; i++)
        if (i != menu && rdg32(tab + i * 4) == id) return true;
    return false;
}
static void jfront_tick(void *o)
{
    int f = dsp_audio_java_front();
    if (f != java_front) {
        LOGI("dspa", "Java application %s (Java volume trim %+d dB%s)", f ? "in front" : "left the front",
             jtrim * JTRIM_STEP_DB, jtrim <= JTRIM_MUTE ? ", muted" : "");
        java_front = f;
    }
    htimer_mod_in(jfront_t, 200000000ull);
}
/* a firmware gain (Q15) with the Java trim (while Java is in front); any thread */
unsigned dsp_audio_java_trim(unsigned g)
{
    int t = jtrim;
    if (!java_front || !t || !g) return g;
    if (t <= JTRIM_MUTE) return 0;
    double v = g * __builtin_pow(10.0, t * JTRIM_STEP_DB / 20.0), cap = g > 32768 ? g : 32768;
    return (unsigned)(t > 0 && v > cap ? cap : v);
}
int dsp_audio_java_trim_db(void) { return jtrim <= JTRIM_MUTE ? -99 : jtrim * JTRIM_STEP_DB; }
/* input filter (thread F): VOL+/VOL- while Java is in front -> trim; the release of a taken press is taken too */
int dsp_audio_volkey(int code, int down)
{
    static bool taken[2];
    static int enabled = -1;
    if (code != EKEY_VOL_UP && code != EKEY_VOL_DOWN) return 0;
    int i = code == EKEY_VOL_DOWN;
    if (!down) { bool t = taken[i]; taken[i] = false; return t; }
    if (enabled < 0) { const char *e = getenv("EL71_JAVA_VOLKEYS"); enabled = !e || atoi(e) != 0; }
    if (!enabled || !dsp_audio_java_front()) return 0;
    taken[i] = true;
    java_front = 1;
    int t = jtrim + (i ? -1 : 1);
    jtrim = t < JTRIM_MUTE ? JTRIM_MUTE : t > JTRIM_MAX ? JTRIM_MAX : t;
    if (jtrim <= JTRIM_MUTE) LOGI("dspa", "Java volume (Nokia volume keys): muted");
    else LOGI("dspa", "Java volume (Nokia volume keys): %+d dB", jtrim * JTRIM_STEP_DB);
    return 1;
}

/* ---- the engine's output: one volume model, one entry to the mixer ---- */
/* gain of a source (Q15) by the firmware's level semantics:
 *   media (PcmPlayer, ADPCM, MIDI: media player, ringtones, Java): PASIC loudspeaker amp reg 0x50/0x53 (set per sound);
 *   AMR (voiceband player; the PASIC amp is muted then, 0x99): DSP cmd 40 level on the same curve (same media step ->
 *   same loudness as an MP3);
 *   tone generator: DSP cmd 40 level, old curve (tone_gain);
 *   key click: generated in the PASIC, its tone level is in the waveform (dsp_audio_click) -> unity;
 *   all but the click: x the Java trim of the Nokia volume keys while a Java application is in front */
static unsigned src_gain(int sch)
{
    switch (sch) {
    case SND_CH_AMR: return dsp_audio_java_trim(dsp_audio_step_gain(da.vb_level - 1));
    case SND_CH_TONE: return dsp_audio_java_trim(tone_gain(da.vb_level));
    case SND_CH_CLICK: return (unsigned)db_q15(0);
    default: return dsp_audio_java_trim(speaker_gain());
    }
}
static void out(int sch, const int16_t *pcm, unsigned frames, unsigned ch, unsigned rate)
{
    if (!frames) return;
    snd_start();
    snd_push_ch(sch, pcm, frames, ch, rate ? rate : 8000, src_gain(sch));
}
/* pacing of a block-fed player (one rule for all): ask for the next block in `dur` (the block's length), at once
 * while its source has less than TARGET_FRAMES buffered (stream start), later when it holds more than that */
static uint64_t pace(int sch, uint64_t now, uint64_t dur)
{
    unsigned fill = snd_fill_ch(sch);
    if (fill > TARGET_FRAMES) return now + (uint64_t)(fill - TARGET_FRAMES) * 1000000000ull / SND_RATE + 1000000ull;
    return now + (fill < TARGET_FRAMES ? 1000000ull : dur);
}

static uint32_t dsp_ptr(uint32_t a)   /* DSP shared RAM pointers: read through the plain-memory alias */
{
    if (a >= 0xF6001000u && a < 0xF6002800u) return a - 0xF6000000u + MMIO_ALIAS_DSP;
    return a;
}
static void rd_words(uint32_t buf, uint16_t *dst, unsigned words)
{
    for (unsigned i = 0; i < words; i++) {
        uint32_t a = dsp_ptr(buf + i * 2);
        dst[i] = mem_readable(a, 2) ? *(volatile uint16_t *)(uintptr_t)a : 0;
    }
}

static bool midi_block(int n, int16_t *pcm, unsigned *frames, unsigned *rate, unsigned *ch, uint16_t *pid, int *line);
static void midi_trace(const char *where);

/* ARM -> DSP: COM_SET bits 3..15 (buffer flags) */
void dsp_audio_com_set(uint32_t bits)
{
    static int16_t pcm[0x800];
    static uint16_t raw[0x800];
    midi_trace("set");
    for (int n = 3; n < 16; n++) {
        if (!(bits & (1u << n))) continue;
        uint16_t pid = 0;
        int line = -1;
        unsigned frames = 0, ch = 1, rate = 0;
        uint64_t dur = 0;
        int pi = -1;
        int sch = SND_CH_MAIN;           /* mixer source (snd.h) */
        bool midi = false;       /* MIDI: paced by the frames it rendered (none: real time) */   /* voiceband player: the PASIC amp is muted (0x99), volume = DSP cmd 40 level */
        for (int i = 0; i < NPLAYERS; i++) {
            uint32_t p = PLAYER_BASE + (uint32_t)i * PLAYER_SIZE;
            if (rd8(p + 0xAAC) == n && rd32(p + 0x28) && rd16(p) >> 8 == 0x50) { pi = i; break; }
        }
        if (!da.logged_tabs) {
            da.logged_tabs = true;
            dump_tabs("first flag");
        }
        if (pi >= 0) {                   /* PcmPlayer: PCM block */
            uint32_t p = PLAYER_BASE + (uint32_t)pi * PLAYER_SIZE;
            uint32_t buf = rd32(p + 0x28), words = rd32(p + 0x3C);
            rate = rd32(p + 0x40), ch = rd32(p + 0x44);
            pid = rd16(p);
            if (ch < 1 || ch > 2) ch = 1;
            if (words > 0x800) words = 0x800;
            rd_words(buf, (uint16_t *)pcm, words);
            frames = words / ch;
            sch = SND_CH_PCM0 + pi;
            if (rate != da.last_rate || ch != da.last_ch)
                LOGI("dspa", "PcmPlayer %04x flag %d: %u Hz, %u ch, %u words/block, DSP buffer %08x", pid, n, rate, ch,
                     words, buf);
            line = -1;
            uint16_t p2;
            int l2;
            for (int t = 0; t < 3 && line < 0; t++)
                for (int e = 0; e < 15 && line < 0; e++)
                    for (int k = 0; k < 2; k++) {
                        uint32_t a = cb_tab[t] + (uint32_t)e * 12;
                        if (rd32(a + 4 + (uint32_t)k * 4) && rd16(a + (uint32_t)k * 2) == pid) { line = (int)cb_line[t]; break; }
                    }
            if (line < 0 && !find_cb(0x50, &p2, &l2)) line = l2;
            dur = rate ? (uint64_t)frames * 1000000000ull / rate : 20000000ull;
        } else if (midi_block(n, pcm, &frames, &rate, &ch, &pid, &line)) {
            dur = 20000000ull;
            midi = true;
            sch = SND_CH_MIDI;
        } else if (n == 9 && !find_cb(0x51, &pid, &line)) {   /* ADPCM player (T_PlayAdpcm): IMA chunks, 20 ms */
            uint32_t st = 0xA8EFB9CCu + (uint32_t)(pid & 0xFF) * 0x21Cu;
            rd_words(rd32(st + 0x124), raw, 0x60);
            int k = ima_request(raw, pcm);
            if (k < 0) {
                if (log_once(0xDA52000000000ull)) LOGW("dspa", "ADPCM %04x: unknown chunk layout", pid);
                k = 0;
            }
            frames = (unsigned)k;
            sch = SND_CH_ADPCM;
            rate = frames ? snap_rate(frames * 50) : 8000;
            dur = 20000000ull;
            if (rate != da.last_rate || ch != da.last_ch)
                LOGI("dspa", "ADPCM player %04x flag %d: IMA %u samples/20 ms -> %u Hz mono, state %08x", pid, n, frames,
                     rate, st);
        } else if (n == 13 && !find_cb(0x52, &pid, &line)) {
            /* AMR player (group 0x52, FUN_a06e05ac): per flag the ARM copies ONE AMR frame in storage format
             * (header byte + speech bits, RFC 4867 octet mode) to the DSP shared RAM F6001202 and adds 20 ms;
             * decoded here with opencore-amrnb (third_party/) -> 160 samples 8 kHz mono */
            static void *amr;
            static uint8_t fr[32];
            static const uint8_t fsz[16] = { 12, 13, 15, 17, 19, 20, 26, 31, 5, 0, 0, 0, 0, 0, 0, 0 };
            const uint8_t *src = (const uint8_t *)(uintptr_t)(MMIO_ALIAS_DSP + 0x1202u);
            if (!amr) amr = Decoder_Interface_init();
            memcpy(fr, src, sizeof fr);
            unsigned ft = (fr[0] >> 3) & 15;
            if (da.amr_frames < 3)
                LOGI("dspa", "AMR %04x frame %llu: hdr %02x (mode %u, %u bytes) %02x %02x %02x %02x", pid,
                     (unsigned long long)da.amr_frames, fr[0], ft, fsz[ft] + 1, fr[1], fr[2], fr[3], fr[4]);
            da.amr_frames++;
            if (amr && !(fr[0] & 0x83) && (ft <= 8 || ft == 15)) {
                Decoder_Interface_Decode(amr, fr, pcm, 0);
                frames = 160;
            } else {
                memset(pcm, 0, 320);
                frames = 160;
                da.amr_bad++;
            }
            ch = 1;
            rate = 8000;
            dur = 20000000ull;
            sch = SND_CH_AMR;
        } else {
            da.unknown_flags++;
            if (log_once(0xDA50000000000ull | (unsigned)n)) {
                LOGI("dspa", "COM_SET flag %d: no player for it (pc=%08x) - left alone", n, bus_cur_pc);
                dump_tabs("unknown flag");
            }
            continue;                    /* not ours: stays 0 in COM_STATUS as before */
        }
        da.last_rate = rate, da.last_ch = ch;
        out(sch, pcm, frames, ch, rate);
        da.blocks++;
        da.frames_in += frames;
        da.status |= (uint16_t)(1u << n);
        uint64_t now = host_now_ns();
        da.flag[n].busy = true;
        da.flag[n].line = line;
        da.flag[n].midi = midi;
        da.flag[n].ch = sch;
        if (line < 0 && log_once(0xDA51000000000ull | pid))
            LOGW("dspa", "player %04x: no DSP interrupt callback registered - the next block will not come", pid);
        /* ring low (stream start): ask for the next block almost at once */
        /* MIDI: the DSP takes an event block every 20 ms whatever the host sink does (see consume) */
        da.flag[n].due = midi ? now + (frames && snd_fill_ch(sch) < TARGET_FRAMES ? 1000000ull : dur) : pace(sch, now, dur);
        arm_timer();
    }
}

uint32_t dsp_audio_status(void) { return da.status; }

/* AuMa (audio manager, auma/ sources) keeps its handles in lists: A8E367E8 + 4*i (i = 0..7) and A8E36778 + 0xC, each a
 * pointer to {first node}, node = {next, ?, ?, handle}, handle = {u16 id, .. +0xD, +0xE state, +0x10 type ..}.
 * AuMa_Stop (A062F374) / AuMa_ReleaseHandle (A062F440) look only in +0x1C, +0xC and A8E36778+0xC and SExit when the
 * id is elsewhere (svc 2 r1 0x6D at A062F3B8 / A062F3E0 / A062F4.. ) */
void dsp_audio_fatal_dump(int lvl)
{
    static const uint32_t lists[9] = { 0xA8E367E8u, 0xA8E367ECu, 0xA8E367F0u, 0xA8E367F4u, 0xA8E367F8u, 0xA8E367FCu,
                                       0xA8E36800u, 0xA8E36804u, 0xA8E36784u };
    for (int i = 0; i < 9; i++) {
        uint32_t l = rd32(lists[i]);
        if (!l) continue;
        uint32_t n = rd32(l);
        char s[400]; int k = 0;
        for (int j = 0; n && j < 16 && k < (int)sizeof s - 40; j++, n = rd32(n)) {
            uint32_t h = rd32(n + 12);
            k += snprintf(s + k, sizeof s - (size_t)k, " [%08x id %04x st %u ty %u d %u x24 %u]", h, rd16(h), rd8(h + 0xE),
                          rd8(h + 0x10), rd8(h + 0xD), rd8(h + 0x24));
        }
        log_msg(lvl, "auma", "list %08x:%s", lists[i], k ? s : " (empty)");
    }
    for (int i = 0; i < 2; i++) {
        uint32_t pl = 0xA8F0245Cu + (uint32_t)i * 0x70;     /* MIDI_PLAYERS */
        log_msg(lvl, "auma", "MIDI player %d (%04x): state %u sub %u pos %u len %u end %u", i, rd16(pl), rd8(pl + 0x4E),
                rd8(pl + 0x4F), rd32(pl + 0x1C), rd32(pl + 0x0C), rd32(pl + 0x50));
    }
}

/* AMR recorder (T_RecAmr, group 0x58: voice recorder and the sound track of the camera's video recording).
 * Firmware (RE 2026-12-07, decomp A06E0DA0 / A06E0F1C / A0985FC0): pipe 2 cmd 25 p0 = 0x100 | mode << 12 starts the
 * DSP AMR encoder (video: 0x7100 = 12.2 kbit/s), p0 = 0 stops it.  Per 20 ms the DSP puts one frame in storage format
 * (header byte FT << 3 | Q, then the speech bits) at the shared-RAM address the recorder state holds at
 * A8EFBF7C + 0x2C (0x0F1011E0 = F60011E0 through the plain-memory alias), sets COM_STATUS bit 14 and raises
 * DSP_SRC3; the callback A06E0DA1 (cb table, cepid 5800) copies FT-table bytes (A086B990) into its buffer and clears
 * bit 14 with COM_CLEAR (F6000020).  The stub has no encoder and no microphone: it delivers SILENT frames of the
 * requested mode.  Without frames the video recorder never finishes its sound track: "An error occurred!" ~7 s after
 * Stop and the camera hangs in CamAE_Video_GoalAbort (destroying) -> EL71 frozen.
 * The frames are the host microphone (--mic, snd.h: opened only while recording) encoded with opencore-amrnb
 * (third_party/, the encoder half added 2026-12-07); without a microphone: silence, encoded the same way. */
#define REC_STATE 0xA8EFBF7Cu
#define REC_FLAG 14
static struct { bool on, primed; int mode; htimer_t *t; uint64_t frames, overruns, bad_ptr, short_frames; int line; void *enc; } rec;
static void rec_samples(int16_t *pcm)
{
    /* 160 microphone samples (8 kHz): the live ring of the mic thread (--mic alsa) or --mic file:; the first frame
     * waits for 40 ms in the ring so that the 20 ms timer and the capture periods do not starve each other */
    size_t got = 0;
    int16_t v;
    if (mic_file_next(&v)) {
        pcm[0] = v;
        for (got = 1; got < 160 && mic_file_next(&v); got++) pcm[got] = v;
    } else if (rec.primed || pmb887x_afe_mic_fill() >= 320) {
        rec.primed = true;
        got = pmb887x_afe_mic_pop(pcm, 160);
    }
    if (got < 160) {
        if (rec.primed) rec.short_frames++;
        memset(pcm + got, 0, (160 - got) * 2);
    }
}
static void rec_tick(void *o)
{
    if (!rec.on) { htimer_stop(rec.t); return; }
    if (da.status & (1u << REC_FLAG)) { rec.overruns++; return; }   /* the ARM has not taken the last frame yet */
    static const uint8_t fsz[8] = { 12, 13, 15, 17, 19, 20, 26, 31 };
    uint32_t p = dsp_ptr(rd32(REC_STATE + 0x2C));
    int m = rec.mode & 7;
    if (p < MMIO_ALIAS_DSP + 0x1000u || p + 32 > MMIO_ALIAS_DSP + 0x2800u || !mem_writable(p, 32)) {
        if (!rec.bad_ptr++) LOGW("dspa", "AMR recorder: frame pointer %08x outside the DSP shared RAM", rd32(REC_STATE + 0x2C));
        return;
    }
    uint8_t *d = (uint8_t *)(uintptr_t)p;
    int16_t pcm[160];
    uint8_t fr[64];
    rec_samples(pcm);
    if (!rec.enc) rec.enc = Encoder_Interface_init(0);
    int k = rec.enc ? Encoder_Interface_Encode(rec.enc, (enum Mode)m, pcm, fr, 0) : 0;
    if (k == fsz[m] + 1) memcpy(d, fr, (size_t)k);
    else {                               /* no encoder: a silent frame (header + zero parameters) */
        d[0] = (uint8_t)(m << 3 | 4);
        memset(d + 1, 0, fsz[m]);
    }
    if (rec.frames++ == 0) LOGI("dspa", "AMR recorder: first frame (mode %d, %u bytes) at %08x, DSP_SRC%d", m, fsz[m] + 1,
                                rd32(REC_STATE + 0x2C), rec.line);
    da.status |= (uint16_t)(1u << REC_FLAG);
    scu_dsp_irq((unsigned)rec.line);
    da.irqs++;
}
static void rec_cmd(const uint16_t *par)
{
    if (!rec.t) rec.t = htimer_new("dsp-amrrec", rec_tick, NULL);
    if (par[0]) {
        uint16_t pid;
        rec.mode = (par[0] >> 12) & 7;
        rec.line = find_cb(0x58, &pid, &rec.line) ? 3 : rec.line;
        if (!rec.on) {
            LOGI("dspa", "AMR recorder start: mode %d (%04x), host microphone -> AMR encoder", rec.mode, par[0]);
            if (rec.enc) Encoder_Interface_exit(rec.enc);
            rec.enc = Encoder_Interface_init(0);
            int16_t drop[256];
            while (pmb887x_afe_mic_pop(drop, 256)) {}   /* stale samples of an earlier capture */
            rec.primed = false;
            mic_afe_state(8000);         /* opens the microphone (privacy: only while recording) */
        }
        rec.on = true;
        da.status &= (uint16_t)~(1u << REC_FLAG);
        htimer_periodic(rec.t, 20000000ull);
    } else if (rec.on) {
        rec.on = false;
        htimer_stop(rec.t);
        mic_afe_state(0);
        LOGI("dspa", "AMR recorder stop: %llu frames (%llu late, %llu short of microphone samples)",
             (unsigned long long)rec.frames, (unsigned long long)rec.overruns, (unsigned long long)rec.short_frames);
    }
}
void dsp_audio_com_clear(uint32_t bits)
{
    if (bits & (1u << REC_FLAG)) da.status &= (uint16_t)~(1u << REC_FLAG);
    /* MIDI stop/end (A06E36E4): the ARM withdraws its pending event block itself (COM_CLEAR 1 << 10) and expects the
     * flag free at once; the DSP keeps its 20 ms interrupt (the tail after the stop counts on it) */
    if (bits & (1u << 10)) da.status &= (uint16_t)~(1u << 10);
}

/* Tone generator (key tones "Tone", network/alert beeps): pipe 1 cmd 43 with p0 = FFF7 starts two sines, p4/p5 =
 * cos(2 pi f / 8000) in Q15 (digit 5: 3FC4 = 1336 Hz, 694B = 770 Hz), p2 = level (0x0800 for key tones); the same
 * command with p4 = p5 = 0 stops it (key tone: after 0.3 s).  Volume = voiceband level (cmd 40).
 * Matched to the real DSP (2026-12-09, --dsp=lle on the PC, i2s2 at 32 kHz, digits 1/5/9/0 and the Settings preview):
 * clean sines (images < -59 dB), each sine 2 x level (0x0800 -> ~4000, peak ~8000 for two), no attack ramp, cut at
 * the stop command (300 ms on, ~1 ms tail of the interpolation filter).  So: synthesised directly at 48 kHz (no
 * 8 kHz -> 48 kHz linear-interpolation images, which were at -26..-30 dB), 2 x level per sine (was 4 x: +6 dB too
 * loud), generated against the clock only TONE_LEAD_NS ahead (the old 60 ms ring fill made every tone 360 ms long),
 * 1 ms fade at the stop. */
static struct { bool on; double ph[2], w[2], amp; htimer_t *t; uint64_t n, until, t0, done; unsigned total; } tg;
/* safety (2026-12-07, user report: a shrill endless beep while a Java game hung the UI): a tone the firmware forgets
 * to stop ends by itself after TONE_MAX_NS; single high tones (cf05 = ~2.5 kHz "error" beep) are 12 dB quieter */
#define TONE_MAX_NS 1500000000ull
#define TONE_LEAD_NS 30000000ull     /* generated ahead of real time (thread F timer jitter margin) */
#define TONE_BLK 240                 /* 5 ms at 48 kHz */
static void tone_gen(int16_t *blk, unsigned n, bool fade)
{
    for (unsigned i = 0; i < n; i++) {
        double v = 0;
        for (int k = 0; k < 2; k++) {
            if (tg.w[k] == 0) continue;
            v += __builtin_sin(tg.ph[k]);
            tg.ph[k] += tg.w[k];
            if (tg.ph[k] > 6.283185307179586) tg.ph[k] -= 6.283185307179586;
        }
        v *= tg.amp * (fade ? (double)(n - i) / n : 1.0);
        blk[i] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
    }
}
static void tone_tick(void *o)
{
    if (!tg.on) return;
    static int16_t blk[TONE_BLK];
    uint64_t now = host_now_ns();
    if (now >= tg.until) {
        LOGI("dspa", "tone auto-off after %.1f s (no stop command)", TONE_MAX_NS / 1e9);
        tg.on = false;
        return;
    }
    uint64_t due = (now - tg.t0 + TONE_LEAD_NS) * SND_RATE / 1000000000ull;
    while (tg.done + TONE_BLK <= due && snd_fill_ch(SND_CH_TONE) < TARGET_FRAMES * 2) {
        tone_gen(blk, TONE_BLK, false);
        out(SND_CH_TONE, blk, TONE_BLK, 1, SND_RATE);
        tg.done += TONE_BLK;
        tg.n++;
    }
    htimer_mod(tg.t, now + 5000000ull);
}
static void tone_cmd(const uint16_t *par)
{
    if (!tg.t) tg.t = htimer_new("dsp-tone", tone_tick, NULL);
    if (!par[4] && !par[5]) {
        if (tg.on) {
            static int16_t tail[SND_RATE / 1000];        /* 1 ms fade instead of a hard cut */
            tone_gen(tail, SND_RATE / 1000, true);
            out(SND_CH_TONE, tail, SND_RATE / 1000, 1, SND_RATE);
            LOGD("dspa", "tone off (%llu ms generated)", (unsigned long long)(tg.done * 1000 / SND_RATE));
        }
        tg.on = false;
        htimer_stop(tg.t);
        return;
    }
    double c[2];
    for (int k = 0; k < 2; k++) {
        uint16_t q = par[4 + k];
        c[k] = q ? (int16_t)q / 32768.0 : 0;
        /* f = acos(c) * 8000 / 2 pi -> phase step at 48 kHz; sine phase 0 at the start (as the DSP) */
        tg.w[k] = q ? __builtin_acos(c[k]) * 8000.0 / SND_RATE : 0;
        if (!tg.on) tg.ph[k] = 0;
    }
    tg.amp = (par[2] ? par[2] : 0x800) * 2.0;     /* 0x0800 -> 4096 per sine, as the real DSP's i2s output */
    /* a single sine above 2 kHz (cos(2 pi f / 8000) < 0) -> quarter amplitude */
    if ((!c[0] || !c[1]) && (c[0] + c[1]) < 0.0) tg.amp *= 0.25;
    tg.until = host_now_ns() + TONE_MAX_NS;
    if (!tg.on && tg.total++ < 20) LOGI("dspa", "tone on: %04x %04x level %04x", par[4], par[5], par[2]);
    if (!tg.on) { tg.t0 = host_now_ns(); tg.done = 0; tg.n = 0; }
    tg.on = true;
    tone_tick(NULL);
}

/* Key click (Phone settings > Key tones = "Click"; 2026-12-09).  Not a DSP sound: SoundAE_PlayKeySound A05A365C reads
 * AUDIO_KEY_TONES (A05A5A78 -> A064174A: 0 off, 1 click, 2 tone/DTMF); click -> A062FBB0 "-> AuMa_KeyClick" ->
 * A01A7DB6 sends message 9 to the audio driver task T_ADDTHR (A04B233E, queue A8E0A608), case 9 -> A01AF6E2: creates
 * the player process P_PlayClick (pid 4F00, A06025BC format 0) once and sends it 0x1608 -> A06E2886: init PASIC
 * registers once (A06E27AC -> A04FC42C: reg 0x44 bits 7..6 = tone level, reg 0x46 = click duration code 4..0 |
 * modulation 6..5, EEPROM block 0x8C or defaults level 1, duration 7, modulation 3), then pasic_MonoControl A04FCBA8:
 * reg 0x42 |= 0x08 = D1094XX_MONO_CONTROL_KEY_CLICK_EN, and reg 0x44 gain.  The click is generated by the PASIC itself
 * (dev/pmic.c calls this on every write of 0x42 with bit 3), so neither the DSP stub nor the DSP emulation sees it:
 * it is played here in both DSP modes, as its own mixer source (snd.h SND_CH_CLICK), on top of whatever plays.
 * D1094 has no public datasheet: the sound is an approximation of a short PASIC tick (duration code + 1 ms of a
 * 2 kHz square burst with a fast decay, amplitude by tone level).  Thread F. */
void dsp_audio_click(void)
{
    static unsigned clicks;
    uint8_t ctl = pmic_reg(0x46), g2 = pmic_reg(0x44);
    unsigned dur_ms = (ctl & 0x1F) + 1, level = g2 >> 6;
    static const double lv[4] = { 0.15, 0.25, 0.4, 0.6 };
    static int16_t pcm[SND_RATE * 33 / 1000];
    unsigned n = SND_RATE * dur_ms / 1000;
    double a = lv[level] * 32767.0, tau = SND_RATE * 0.0025;
    for (unsigned i = 0; i < n; i++) {
        double sq = ((i * 2000u * 2u / SND_RATE) & 1) ? -1.0 : 1.0;      /* 2 kHz square */
        double env = __builtin_exp(-(double)i / tau) * (i < 24 ? i / 24.0 : 1.0);
        pcm[i] = (int16_t)(sq * env * a);
    }
    out(SND_CH_CLICK, pcm, n, 1, SND_RATE);
    if (clicks++ < 10 || getenv("EL71_DSPA_CMDLOG"))
        LOGI("dspa", "key click %u (PASIC 42=%02x 44=%02x 46=%02x): %u ms, level %u", clicks, pmic_reg(0x42), g2, ctl,
             dur_ms, level);
}

/* MIDI (T_PlayMidi, processes P_PlayMidi0/1 = pid 0x5300/0x5301, group 0x53; RE 2026-12-07, decomp A06E3850 ..
 * A06E422C, sequencer A0779646 / A077B33A).  The ARM parses the SMF itself (sequencer A077xxxx, voices and instruments
 * from the table A086BA64) and feeds the DSP wavetable synth with its own event words; the DSP only renders.
 * Player structs A8F0245C + i * 0x70: +0x4E state (0 idle, 1 download, 2 play, 3 paused, 4 stop, 5 end), +0x38 / +0x0C
 * the SMF data and length, +0x1C position (ms, +20 per buffer).  DSP buffer F6001BB6 (A0A7614C).
 * Start: buffer[0] = FFFF, state 1: the synth program (A086DCBE, 0x155D words) goes to the DSP in chunks, one per
 * pipe 1/2 cmd 28 (buffer[0] = count, then words); the DSP acknowledges a chunk by writing FFFF to buffer[0] and
 * raising its interrupt (callback A06E3AE8 through the cb table entry of group 0x53).  Then state 2: per DSP interrupt,
 * if COM_STATUS bit 10 is clear, the ARM writes 4 x 0x80 bytes of events (5 ms each, B800 = nothing) and sets bit 10;
 * cmd 45 / 49 (pipe 2 / 1) start and stop.  Here: chunks acknowledged at once, every 20 ms block is played by a host
 * synthesizer from the SMF itself (see midi_render). */
#define MIDI_PLAYERS 0xA8F0245Cu
#define MIDI_FLAG 10
#define MIDI_BUF (MMIO_ALIAS_DSP + 0x1BB6u)
static struct { htimer_t *t; int line; uint64_t acks, acks_held, blocks, jumps; uint32_t data, len, last_pos, prev_pos; bool loaded; } md;
static int midi_player(int state)
{
    for (int i = 0; i < 2; i++)
        if (rd16(MIDI_PLAYERS + (uint32_t)i * 0x70) >> 8 == 0x53 && (state < 0 || rd8(MIDI_PLAYERS + (uint32_t)i * 0x70 + 0x4E) == state))
            return i;
    return -1;
}
/* EL71_MIDI_TRACE=1: log every state change of the two MIDI player structs (state +0x4E, sub +0x4F, pos +0x1C) */
static void midi_trace(const char *where)
{
    static int on = -1;
    static uint8_t last[2][2];
    if (on < 0) on = getenv("EL71_MIDI_TRACE") != NULL;
    if (!on) return;
    for (int i = 0; i < 2; i++) {
        uint32_t pl = MIDI_PLAYERS + (uint32_t)i * 0x70;
        uint8_t st = rd8(pl + 0x4E), sub = rd8(pl + 0x4F);
        if (st == last[i][0] && sub == last[i][1]) continue;
        last[i][0] = st, last[i][1] = sub;
        LOGI("dspa", "MIDI trace %s: player %d (%04x) state %u sub %u pos %u len %u flag10 %d pc=%08x", where, i,
             rd16(pl), st, sub, rd32(pl + 0x1C), rd32(pl + 0x0C), (da.status >> MIDI_FLAG) & 1, bus_cur_pc);
    }
}
static void midi_ack_tick(void *o)
{
    midi_trace("ack");
    /* the downloading player's callback (A06E3AE8 -> A06E3A2C) only looks at the acknowledge while COM flag 10 is
     * free: with another player's block pending, the acknowledge comes with the interrupt that frees the flag */
    if (da.flag[MIDI_FLAG].busy && da.flag[MIDI_FLAG].line == md.line) { md.acks_held++; return; }
    if (md.line >= 0) { scu_dsp_irq((unsigned)md.line); da.irqs++; }
}
static void midi_chunk(void)
{
    uint16_t pid;
    if (midi_player(1) < 0 || find_cb(0x53, &pid, &md.line)) {
        if (log_once(0xDA53000000000ull))
            LOGI("dspa", "cmd 28: no MIDI player in download state (players %04x/%u %04x/%u, cb %d)", rd16(MIDI_PLAYERS),
                 rd8(MIDI_PLAYERS + 0x4E), rd16(MIDI_PLAYERS + 0x70), rd8(MIDI_PLAYERS + 0x70 + 0x4E), find_cb(0x53, &pid, &md.line));
        return;
    }
    if (!md.t) md.t = htimer_new("dsp-midi", midi_ack_tick, NULL);
    volatile uint16_t *b = (volatile uint16_t *)(uintptr_t)MIDI_BUF;
    if (md.acks++ < 2) LOGI("dspa", "MIDI %04x: synth program chunk of %u words (DSP_SRC%d)", pid, b[0] & 0x7FFF, md.line);
    b[0] = 0xFFFF;
    htimer_mod(md.t, host_now_ns() + 500000ull);
}
static bool midi_block(int n, int16_t *pcm, unsigned *frames, unsigned *rate, unsigned *ch, uint16_t *pid, int *line)
{
    if (n != MIDI_FLAG || find_cb(0x53, pid, line)) return false;
    int pi = midi_player(2);             /* the playing one (P_PlayMidi0: media player, 1: previews ...) */
    if (pi < 0) pi = midi_player(5);
    if (pi < 0) pi = midi_player(-1);
    uint32_t pl = MIDI_PLAYERS + (uint32_t)(pi < 0 ? 0 : pi) * 0x70;
    if (md.blocks++ < 400 && getenv("EL71_MIDI_DUMP")) {
        const volatile uint16_t *b = (const volatile uint16_t *)(uintptr_t)MIDI_BUF;
        char s[4 * 64 * 5 + 64]; int k = 0;
        for (int j = 0; j < 4; j++) {
            k += snprintf(s + k, sizeof s - (size_t)k, " |");
            for (int i = 0; i < 64 && k < (int)sizeof s - 8; i++) {
                if (b[j * 64 + i] == 0xB800 && i) break;
                k += snprintf(s + k, sizeof s - (size_t)k, " %04x", b[j * 64 + i]);
            }
        }
        LOGI("dspa", "MIDI blk %llu st %u pos %u data %08x len %u:%s", (unsigned long long)md.blocks, rd8(pl + 0x4E),
             rd32(pl + 0x1C), rd32(pl + 0x38), rd32(pl + 0x0C), s);
    }
    /* the song the player is playing: (re)load when it changes (same bytes again: kept) */
    uint32_t data = rd32(pl + 0x38), len = rd32(pl + 0x0C), pos = rd32(pl + 0x1C);
    if (!md.loaded || data != md.data || len != md.len) {
        md.data = data, md.len = len;
        md.loaded = len >= 14 && len <= 0x30D40 && mem_readable(data, len) &&
                    midi_synth_load((const uint8_t *)(uintptr_t)data, len) == 0;
        if (!md.loaded && log_once(0xDA54000000000ull | len))
            LOGW("dspa", "MIDI %04x: song at %08x (%u bytes) not loaded", *pid, data, len);
    }
    if (md.blocks > 1 && pos != md.last_pos + 20 && pos != md.last_pos && md.jumps++ < 50)
        LOGI("dspa", "MIDI %04x: position %u -> %u ms", *pid, md.last_pos, pos);
    md.last_pos = pos;
    *rate = (unsigned)midi_synth_rate();
    *ch = 2;
    *frames = *rate / 50;
    /* position not advancing (end of the song: the player sends empty blocks until it stops): let the tails ring */
    if (md.loaded) midi_synth_render(pos == md.prev_pos ? -1.0 : pos >= 20 ? pos - 20.0 : 0, pcm, *frames);
    else memset(pcm, 0, *frames * 4u);
    md.prev_pos = pos;
    return true;
}

/* gsm/voicepath.c (weak: the call audio of the GSM bridge follows EL71's hands-free and speech volume) */
void __attribute__((weak)) gsm_audio_handsfree(bool on) { (void)on; }
void __attribute__((weak)) gsm_speech_volume(int level) { (void)level; }
void __attribute__((weak)) gsm_speech_volume_cmd40(int level) { (void)level; }

void dsp_audio_cmd(int pipe, int16_t cmd, const uint16_t *par)
{
    if (pipe == 0) {
        if (getenv("EL71_DSPA_CMDLOG"))
            LOGI("dspa", "pipe 0 cmd %d: %04x %04x %04x %04x %04x %04x pc=%08x", cmd, par[0], par[1], par[2], par[3],
                 par[4], par[5], bus_cur_pc);
        return;
    }
    midi_trace("cmd");
    if ((pipe == 1 || pipe == 2) && cmd == 28) midi_chunk();
    if (pipe == 1 && cmd == 43 && par[0] == 0xFFF7) tone_cmd(par);
    if (pipe == 2 && cmd == 25) rec_cmd(par);
    if (pipe == 1 && cmd == 40 && (par[0] & 0x4000) && par[3] != da.vb_level) {
        da.vb_level = par[3];
        LOGI("dspa", "voiceband volume: level %d -> AMR gain %u/32768, tones %u/32768", da.vb_level,
             dsp_audio_step_gain(da.vb_level - 1), tone_gain(da.vb_level));
    }
    /* EL71's call audio path (PC loop calls 2026-12-10): cmd 37 {0060 8004 0000 0023 xxxx p5}: p5 0x0042 = handset,
     * 0x0022 = hands-free (Options -> Handsfree); cmd 52 {0003 ..} p3 = the earpiece speech volume level; with
     * hands-free on only cmd 40 {gain gain 0010 level 0000 0000} carries it (2026-12-11; tones have p4/p5 set) */
    if (pipe == 1 && cmd == 37 && par[0] == 0x0060 && par[1] == 0x8004) gsm_audio_handsfree((par[5] & 0x0060) == 0x0020);
    if (pipe == 1 && cmd == 52 && par[0] == 0x0003 && par[3] >= 1 && par[3] <= 31) gsm_speech_volume(par[3]);
    if (pipe == 1 && cmd == 40 && par[0] && par[2] == 0x0010 && !par[4] && !par[5] && par[3] >= 1 && par[3] <= 31)
        gsm_speech_volume_cmd40(par[3]);
    if (getenv("EL71_DSPA_CMDLOG") || cmd == 52 || cmd == 18)   /* AFE_REG_UPDATE (voiceband volume), VB_START_TONE */
        LOGI("dspa", "pipe %d cmd %d: %04x %04x %04x %04x %04x %04x pc=%08x", pipe, cmd, par[0], par[1], par[2], par[3],
             par[4], par[5], bus_cur_pc);
    LOGD("dspa", "pipe %d cmd %d: %04x %04x %04x %04x %04x %04x pc=%08x", pipe, cmd, par[0], par[1], par[2], par[3],
         par[4], par[5], bus_cur_pc);
}

static int da_init(void)
{
    da.t = htimer_new("dsp-audio", consume, NULL);
    da.vb_level = 4;
    jfront_t = htimer_new("java-front", jfront_tick, NULL);
    htimer_mod_in(jfront_t, 200000000ull);
    input_set_key_filter(dsp_audio_volkey);
    return 0;
}
static void da_fini(void)
{
    const snd_stats_t *s = snd_get_stats();
    snd_log_stats();
    if (!da.blocks && !da.unknown_flags) return;
    LOGI("dspa", "blocks %llu (%llu frames in), DSP irqs %llu, waits for the sink %llu, unknown flags %llu, AMR frames %llu "
         "(bad %llu)", (unsigned long long)da.blocks, (unsigned long long)da.frames_in, (unsigned long long)da.irqs,
         (unsigned long long)da.late, (unsigned long long)da.unknown_flags, (unsigned long long)da.amr_frames,
         (unsigned long long)da.amr_bad);
    if (md.acks) LOGI("dspa", "MIDI: %llu synth program chunks acknowledged (%llu with the flag-10 interrupt), %llu blocks",
                      (unsigned long long)md.acks, (unsigned long long)md.acks_held, (unsigned long long)md.blocks);
    LOGI("snd", "48 kHz frames: pushed %llu, written %llu, silence pad %llu, dropped %llu; xruns %u, opens %u, errors %u",
         (unsigned long long)s->pushed, (unsigned long long)s->written, (unsigned long long)s->silence,
         (unsigned long long)s->dropped, s->xruns, s->opens, s->errors);
    dump_tabs("exit");
}
EL71_DEVICE(dsp_audio, .init = da_init, .fini = da_fini, .prio = 151);
