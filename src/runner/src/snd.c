/* snd.c — host sound sink (snd.h): a mixer of SND_NCH sources.  Each source (DSP stub: every PcmPlayer, ADPCM, MIDI,
 * AMR, tone generator, PASIC key click; DSP LLE: its i2s2 / AFE outputs) has its own SPSC ring of 48 kHz stereo S16
 * frames, filled by its producer thread (snd_push_ch: linear resampling, the source's gain applied there), and the
 * thread "snd" mixes all of them (sum with saturation) one 20 ms period at a time with one clock (the device, or real
 * time for the null/file/wav sinks) into a raw ALSA PCM device, a raw file, a WAV file or nowhere.  Concurrent sounds
 * overlap instead of queueing behind each other.  The device is opened on the first sound and closed after ~0.4 s of
 * silence, so it is held only while EL71 plays something.
 * A source starts contributing when its start threshold is buffered (one period; the DSP LLE outputs two: that
 * thread runs in bursts) or its producer has paused for 25 ms (short sounds, e.g. an 8 ms click); a source that runs
 * dry in a period is padded with silence and stops (counted per source).
 * Clock: the mixer runs just in time, when the device holds at most LEAD frames (ALSA: SNDRV_PCM_IOCTL_DELAY; the
 * file/wav/null sinks emulate a device at real time).  The old sink copied the ring into the device as fast as the
 * 4-period ALSA buffer took it: at every device (re)open it wrote ~80 ms at once, before a real-time producer (the
 * DSP LLE i2s2, a tone) had delivered them, so the start of a short sound came out chopped into pieces with silence
 * between them (heard as a stuttering / repeated key tone, 2026-12-09). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <linux/futex.h>
#include <sound/asound.h>
#include "snd.h"
#include "log.h"
#include "ipc.h"

const char *snd_opt;

#define RING_FRAMES (1u << 15)          /* 0.68 s per source */
#define PERIOD 960u                     /* 20 ms */
#define PERIODS 4u
#define IDLE_CLOSE_PERIODS 20u          /* 0.4 s of silence -> close the device */

static const char *const ch_name[SND_NCH] = { "main", "lle2", "pcm0", "pcm1", "pcm2", "adpcm", "midi", "amr", "tone",
                                              "click", "elf" };
static struct chan {
    int16_t ring[RING_FRAMES * 2];
    volatile uint32_t w, r;             /* frame counters; the producer writes w, thread snd writes r */
    struct { unsigned rate, ch; uint32_t pos; int32_t prev[2]; } rs;   /* resampler (producer thread) */
    bool active;                        /* thread snd: contributing to the mix */
    uint32_t seen_w;                    /* thread snd: w at the last look, and when it last changed */
    uint64_t seen_ns;
    uint64_t pushed, dropped, mixed, starts, underruns;
} chs[SND_NCH];
static volatile uint32_t push_seq;      /* futex word: bumped on every push */
static snd_stats_t st;
static volatile uint32_t sleeping;
static int started;
static enum { SINK_NULL, SINK_ALSA, SINK_FILE, SINK_WAV } sink;
static FILE *wav_f;                     /* SINK_WAV: header rewritten on idle and at exit */
static uint64_t wav_frames;
static const char *sink_path;

static snd_tap_fn rec_tap;              /* rsvc_ovl.c recorder */
static int master_q15 = 32768;          /* rsvc_ovl.c master volume */
void snd_set_tap(snd_tap_fn fn) { __atomic_store_n(&rec_tap, fn, __ATOMIC_RELEASE); }
void snd_set_master_q15(int g) { __atomic_store_n(&master_q15, g < 0 ? 0 : g > 32768 ? 32768 : g, __ATOMIC_RELEASE); }

const snd_stats_t *snd_get_stats(void) { return &st; }
unsigned snd_fill_ch(int c) { return (unsigned)c < SND_NCH ? chs[c].w - chs[c].r : 0; }
unsigned snd_ring_frames(void) { return RING_FRAMES; }
void snd_ch_counters(int c, uint64_t *dropped, uint64_t *dry)
{
    if ((unsigned)c >= SND_NCH) { *dropped = *dry = 0; return; }
    *dropped = __atomic_load_n(&chs[c].dropped, __ATOMIC_RELAXED);
    *dry = __atomic_load_n(&chs[c].underruns, __ATOMIC_RELAXED);
}
bool snd_running(void) { return __atomic_load_n(&started, __ATOMIC_ACQUIRE) && sink != SINK_NULL; }
unsigned snd_fill_frames(void)
{
    unsigned m = 0;
    for (int c = 0; c < SND_NCH; c++) { unsigned f = chs[c].w - chs[c].r; if (f > m) m = f; }
    return m;
}

void snd_push_ch(int c, const int16_t *pcm, unsigned frames, unsigned ch, unsigned rate, unsigned gain_q15)
{
    if (!__atomic_load_n(&started, __ATOMIC_ACQUIRE) || !frames || (unsigned)c >= SND_NCH) return;
    struct chan *k = &chs[c];
    if (ch < 1 || ch > 2) ch = 1;
    if (rate < 4000 || rate > 96000) rate = 8000;
    if (rate != k->rs.rate || ch != k->rs.ch) { k->rs.rate = rate; k->rs.ch = ch; k->rs.pos = 0; k->rs.prev[0] = k->rs.prev[1] = 0; }
    uint32_t step = (uint32_t)(((uint64_t)rate << 16) / SND_RATE), np = 0, nd = 0;
    uint32_t w = k->w, room = RING_FRAMES - (w - __atomic_load_n(&k->r, __ATOMIC_ACQUIRE));
    while ((k->rs.pos >> 16) < frames) {
        unsigned i = k->rs.pos >> 16, f = k->rs.pos & 0xFFFF;
        int32_t o[2];
        for (unsigned cc = 0; cc < 2; cc++) {
            unsigned sc = cc < ch ? cc : 0;
            int32_t a = i ? pcm[(i - 1) * ch + sc] : k->rs.prev[sc], b = pcm[i * ch + sc];
            int32_t v = a + (int32_t)(((int64_t)(b - a) * f) >> 16);
            v = (int32_t)(((int64_t)v * gain_q15) >> 15);
            o[cc] = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
        }
        if (room) {
            k->ring[(w & (RING_FRAMES - 1)) * 2] = (int16_t)o[0];
            k->ring[(w & (RING_FRAMES - 1)) * 2 + 1] = (int16_t)o[1];
            w++, room--;
            k->pushed++, np++;
        } else k->dropped++, nd++;
        k->rs.pos += step;
    }
    k->rs.pos -= frames << 16;
    for (unsigned cc = 0; cc < ch; cc++) k->rs.prev[cc] = pcm[(frames - 1) * ch + cc];
    if (ch == 1) k->rs.prev[1] = k->rs.prev[0];
    __atomic_store_n(&k->w, w, __ATOMIC_RELEASE);
    __atomic_fetch_add(&st.pushed, np, __ATOMIC_RELAXED);
    if (nd) __atomic_fetch_add(&st.dropped, nd, __ATOMIC_RELAXED);
    __atomic_fetch_add(&push_seq, 1, __ATOMIC_RELEASE);
    if (__atomic_exchange_n(&sleeping, 0, __ATOMIC_ACQ_REL))   /* signal-handler safe wake-up (thread F traps) */
        syscall(SYS_futex, &push_seq, FUTEX_WAKE_PRIVATE, 1, NULL, NULL, 0);
}
void snd_push(const int16_t *pcm, unsigned frames, unsigned ch, unsigned rate, unsigned gain_q15)
{
    snd_push_ch(SND_CH_MAIN, pcm, frames, ch, rate, gain_q15);
}

/* thread snd: mix one period of every source into out; returns the frames of real (non-padded) sound */
static uint64_t now_ns(void);
/* test knob EL71_SND_TAP=PREFIX: every source's contribution to each mixed period -> PREFIX.<source>.raw (s16le
 * stereo 48 kHz, zeros where it was silent; same timeline as the sink), to check the mix against its sources */
static FILE *tap_f[SND_NCH];
static int tap_on = -1;
static void tap_write(int c, const int16_t *ring, uint32_t r, unsigned n)
{
    static int16_t t[PERIOD * 2];
    if (!tap_f[c]) {
        char path[512];
        snprintf(path, sizeof path, "%s.%s.raw", getenv("EL71_SND_TAP"), ch_name[c]);
        if (!(tap_f[c] = fopen(path, "wb"))) return;
        static int16_t z[PERIOD * 2];       /* align the file to the sink timeline */
        for (uint64_t i = 0; i < st.written / PERIOD; i++) fwrite(z, 4, PERIOD, tap_f[c]);
    }
    memset(t, 0, sizeof t);
    for (unsigned i = 0; i < n; i++) {
        unsigned j = ((r + i) & (RING_FRAMES - 1)) * 2;
        t[i * 2] = ring[j], t[i * 2 + 1] = ring[j + 1];
    }
    fwrite(t, 4, PERIOD, tap_f[c]);
}
static unsigned mix_period(int16_t *out)
{
    static int32_t acc[PERIOD * 2];
    unsigned most = 0;
    uint64_t now = now_ns();
    if (tap_on < 0) tap_on = getenv("EL71_SND_TAP") != NULL;
    memset(acc, 0, sizeof acc);
    for (int c = 0; c < SND_NCH; c++) {
        struct chan *k = &chs[c];
        uint32_t w = __atomic_load_n(&k->w, __ATOMIC_ACQUIRE), r = k->r, avail = w - r;
        unsigned n = 0;
        if (w != k->seen_w) k->seen_w = w, k->seen_ns = now;
        if (!k->active && avail) {
            unsigned start = (c == SND_CH_MAIN || c == SND_CH_LLE2) ? 2 * PERIOD : PERIOD;
            /* a stream still coming in buffers its start threshold first; a paused producer plays what it has */
            if (avail >= start || now - k->seen_ns >= 25000000ull) k->active = true, k->starts++;
        }
        if (k->active) {
            n = avail < PERIOD ? avail : PERIOD;
            for (unsigned i = 0; i < n; i++) {
                unsigned j = ((r + i) & (RING_FRAMES - 1)) * 2;
                acc[i * 2] += k->ring[j];
                acc[i * 2 + 1] += k->ring[j + 1];
            }
            k->mixed += n;
            if (n < PERIOD) {               /* ran dry: silence for the rest, wait for a new start */
                k->active = false;
                if (n && now - k->seen_ns < 25000000ull) k->underruns++;   /* still streaming: a real gap */
            }
            if (n > most) most = n;
        }
        if (tap_on && (n || tap_f[c])) tap_write(c, k->ring, r, n);
        if (n) __atomic_store_n(&k->r, r + n, __ATOMIC_RELEASE);
    }
    for (unsigned i = 0; i < PERIOD * 2; i++)
        out[i] = (int16_t)(acc[i] > 32767 ? 32767 : acc[i] < -32768 ? -32768 : acc[i]);
    if (most < PERIOD) st.silence += PERIOD - most;
    return most;
}
static unsigned lead_frames(void);
/* fixed latency behind the rings: the mixer writes a period when the device holds <= lead, so it holds up to
 * lead + one period */
unsigned snd_lead_us(void) { return (unsigned)((uint64_t)(lead_frames() + PERIOD) * 1000000u / SND_RATE); }
static unsigned lead_frames(void)
{
    static unsigned lead;
    if (!lead) { const char *e = getenv("EL71_SND_LEAD_MS"); lead = e && atoi(e) > 0 ? (unsigned)atoi(e) * (SND_RATE / 1000) : 2 * PERIOD; }
    return lead;
}
static bool any_pending(void)
{
    for (int c = 0; c < SND_NCH; c++)
        if (__atomic_load_n(&chs[c].w, __ATOMIC_ACQUIRE) != chs[c].r) return true;
    return false;
}
static void drop_all(void)
{
    for (int c = 0; c < SND_NCH; c++) { __atomic_store_n(&chs[c].r, __atomic_load_n(&chs[c].w, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE); chs[c].active = false; }
}
void snd_log_stats(void)
{
    for (int c = 0; c < SND_NCH; c++)
        if (chs[c].pushed || chs[c].dropped)
            LOGI("snd", "source %-5s: pushed %llu, mixed %llu, dropped %llu (ring full), starts %llu, ran dry %llu",
                 ch_name[c], (unsigned long long)chs[c].pushed, (unsigned long long)chs[c].mixed,
                 (unsigned long long)chs[c].dropped, (unsigned long long)chs[c].starts,
                 (unsigned long long)chs[c].underruns);
}

void snd_flush_hint(void) {}

/* ------------------------------------------------------------------ raw ALSA */
static void p_mask(struct snd_pcm_hw_params *p, int n, unsigned bit)
{
    struct snd_mask *m = &p->masks[n - SNDRV_PCM_HW_PARAM_FIRST_MASK];
    memset(m, 0, sizeof *m);
    m->bits[bit >> 5] |= 1u << (bit & 31);
}
static void p_int(struct snd_pcm_hw_params *p, int n, unsigned v)
{
    struct snd_interval *i = &p->intervals[n - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];
    i->min = i->max = v;
    i->integer = 1;
}
static int alsa_open(void)
{
    int fd = open(sink_path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { st.open_err = errno; return -1; }
    struct snd_pcm_hw_params hp;
    memset(&hp, 0, sizeof hp);
    for (int n = SNDRV_PCM_HW_PARAM_FIRST_MASK; n <= SNDRV_PCM_HW_PARAM_LAST_MASK; n++)
        memset(hp.masks[n - SNDRV_PCM_HW_PARAM_FIRST_MASK].bits, 0xFF, sizeof hp.masks[0].bits);
    for (int n = SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; n <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL; n++) {
        hp.intervals[n - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min = 0;
        hp.intervals[n - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].max = ~0u;
    }
    hp.rmask = ~0u;
    p_mask(&hp, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
    p_mask(&hp, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
    p_mask(&hp, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
    p_int(&hp, SNDRV_PCM_HW_PARAM_SAMPLE_BITS, 16);
    p_int(&hp, SNDRV_PCM_HW_PARAM_FRAME_BITS, 32);
    p_int(&hp, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
    p_int(&hp, SNDRV_PCM_HW_PARAM_RATE, SND_RATE);
    p_int(&hp, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, PERIOD);
    p_int(&hp, SNDRV_PCM_HW_PARAM_PERIODS, PERIODS);
    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) < 0) {
        st.open_err = errno;
        LOGW("snd", "%s: HW_PARAMS 48000/2/S16 %ux%u failed: %s", sink_path, PERIOD, PERIODS, strerror(errno));
        close(fd);
        return -1;
    }
    struct snd_pcm_sw_params sp;
    memset(&sp, 0, sizeof sp);
    sp.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
    sp.period_step = 1;
    sp.avail_min = PERIOD;
    sp.start_threshold = PERIOD * 2;
    sp.stop_threshold = PERIOD * PERIODS;
    sp.boundary = PERIOD * PERIODS;
    while (sp.boundary * 2 <= 0x7FFFFFFFu - PERIOD * PERIODS) sp.boundary *= 2;
    if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sp) < 0)
        LOGW("snd", "SW_PARAMS failed: %s (continuing)", strerror(errno));
    if (ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
        st.open_err = errno;
        LOGW("snd", "PREPARE failed: %s", strerror(errno));
        close(fd);
        return -1;
    }
    st.dev_rate = SND_RATE, st.dev_ch = 2, st.period = PERIOD, st.periods = PERIODS;
    st.open_err = 0;
    return fd;
}
static int alsa_write(int fd, const int16_t *buf, unsigned frames)
{
    while (frames) {
        struct snd_xferi x = { .buf = (void *)buf, .frames = frames };
        if (ioctl(fd, SNDRV_PCM_IOCTL_WRITEI_FRAMES, &x) < 0) {
            if (errno == EPIPE) {           /* underrun: prepare and go on */
                st.xruns++;
                ioctl(fd, SNDRV_PCM_IOCTL_PREPARE);
                continue;
            }
            if (errno == EINTR) continue;
            st.errors++;
            return -1;
        }
        frames -= (unsigned)x.result;
        buf += x.result * 2;
        st.written += (uint64_t)x.result;
    }
    return 0;
}

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

/* SINK_WAV: (re)write the RIFF header for the frames so far; the file stays readable at any time */
static void wav_header(void)
{
    uint32_t data = (uint32_t)(wav_frames * 4), v;
    uint16_t s;
    uint8_t h[44];
    memcpy(h, "RIFF", 4); v = 36 + data; memcpy(h + 4, &v, 4);
    memcpy(h + 8, "WAVEfmt ", 8); v = 16; memcpy(h + 16, &v, 4);
    s = 1; memcpy(h + 20, &s, 2); s = 2; memcpy(h + 22, &s, 2);
    v = SND_RATE; memcpy(h + 24, &v, 4); v = SND_RATE * 4; memcpy(h + 28, &v, 4);
    s = 4; memcpy(h + 32, &s, 2); s = 16; memcpy(h + 34, &s, 2);
    memcpy(h + 36, "data", 4); memcpy(h + 40, &data, 4);
    long pos = ftell(wav_f);
    fseek(wav_f, 0, SEEK_SET);
    fwrite(h, 1, 44, wav_f);
    fseek(wav_f, pos < 44 ? 44 : pos, SEEK_SET);
    fflush(wav_f);
}
static void wav_atexit(void) { if (wav_f) wav_header(); }

/* call audio (gsm/voicepath.c): while a call's voice path is up, an open ALSA device is not closed when EL71's
 * sounds pause.  Each open/close of pcmC0D0p adds/removes a MultiMedia front end on PRI_MI2S_RX, the back end the
 * call's VoiceMMode1 uses too; EL71 opened it for every key beep / ring-back burst and closed it 0.4 s later
 * (phone 2026-12-11: 5 opens during one call set-up), the last close falling in the first seconds of the
 * conversation.  EL71_SND_CALL_KEEP=0: old behaviour. */
static volatile int keep_open;
void snd_keep_open(bool on)
{
    static int en = -1;
    if (en < 0) { const char *e = getenv("EL71_SND_CALL_KEEP"); en = !(e && !strcmp(e, "0")); }
    __atomic_store_n(&keep_open, on && en, __ATOMIC_SEQ_CST);
}

/* power (pm.c): the sound thread is playing (not parked in its idle futex wait) */
static volatile int snd_started;
int snd_busy(void) { return snd_started && !__atomic_load_n(&sleeping, __ATOMIC_SEQ_CST); }

static void *snd_thread(void *arg)
{
    static int16_t buf[PERIOD * 2];
    int fd = -1;
    FILE *f = NULL;
    unsigned idle = 0;
    uint64_t next = 0;
    for (;;) {
        bool active = (sink == SINK_ALSA && fd >= 0) || (sink != SINK_ALSA && next);
        if (!active && !any_pending()) {    /* idle: sleep until a push */
            uint32_t seen = __atomic_load_n(&push_seq, __ATOMIC_SEQ_CST);
            __atomic_store_n(&sleeping, 1, __ATOMIC_SEQ_CST);
            if (!any_pending()) {
                struct timespec ts = { 1, 0 };
                syscall(SYS_futex, &push_seq, FUTEX_WAIT_PRIVATE, seen, &ts, NULL, 0);
            }
            idle = 0;
            continue;
        }
        if (sink == SINK_ALSA && fd < 0) {
            fd = alsa_open();
            if (fd < 0) {
                if (log_once(0x534E440000000000ull | (unsigned)st.open_err))
                    LOGW("snd", "cannot open %s: %s (sound dropped)", sink_path, strerror(st.open_err));
                drop_all();
                struct timespec ts = { 0, 200000000 };
                nanosleep(&ts, NULL);
                continue;
            }
            st.opens++;
            LOGI("snd", "%s open: 48000 Hz, 2 ch, S16_LE, period %u x %u", sink_path, PERIOD, PERIODS);
            memset(buf, 0, sizeof buf);     /* pre-roll: one period of silence, the device starts at 2 periods */
            if (alsa_write(fd, buf, PERIOD) < 0) { close(fd); fd = -1; continue; }
        } else if (sink != SINK_ALSA && !next) {
            uint64_t t = now_ns();
            static long open_ms = -1;       /* test knob EL71_SND_OPEN_MS: a device that needs time to open (ALSA) */
            if (open_ms < 0) { const char *e = getenv("EL71_SND_OPEN_MS"); open_ms = e ? atol(e) : 0; }
            if (open_ms > 0) {
                struct timespec ts = { open_ms / 1000, (open_ms % 1000) * 1000000L };
                nanosleep(&ts, NULL);
                t = now_ns();
            }
            next = t + (uint64_t)PERIOD * 1000000000ull / SND_RATE;   /* emulated device: pre-roll period queued */
        }
        /* just in time: mix the next period when the device holds at most lead_frames() */
        for (;;) {
            long d;
            if (sink == SINK_ALSA) {
                long dl = 0;
                if (ioctl(fd, SNDRV_PCM_IOCTL_DELAY, &dl) < 0) break;   /* not started / xrun: write now */
                d = dl;
            } else {
                uint64_t t = now_ns();
                if (t > next + 100000000ull) next = t;                   /* way behind (host stall): restart */
                d = next > t ? (long)((next - t) * SND_RATE / 1000000000ull) : 0;
            }
            if (d <= (long)lead_frames()) break;
            uint64_t ns = (uint64_t)(d - (long)lead_frames()) * 1000000000ull / SND_RATE;
            if (ns > 20000000ull) ns = 20000000ull;
            struct timespec ts = { 0, (long)ns };
            nanosleep(&ts, NULL);
        }
        unsigned n = mix_period(buf);
        idle = n ? 0 : idle + 1;
        snd_tap_fn tf = __atomic_load_n(&rec_tap, __ATOMIC_ACQUIRE);
        if (tf) tf(buf, PERIOD);
        int mg = __atomic_load_n(&master_q15, __ATOMIC_ACQUIRE);
        if (mg != 32768)
            for (unsigned i = 0; i < PERIOD * 2; i++) buf[i] = (int16_t)((buf[i] * mg) >> 15);
        if (sink == SINK_ALSA) {
            if (alsa_write(fd, buf, PERIOD) < 0) {
                LOGW("snd", "write failed: %s; closing", strerror(errno));
                close(fd);
                fd = -1;
                continue;
            }
            if (idle >= IDLE_CLOSE_PERIODS && !__atomic_load_n(&keep_open, __ATOMIC_SEQ_CST)) {
                ioctl(fd, SNDRV_PCM_IOCTL_DRAIN);
                close(fd);
                fd = -1;
                LOGD("snd", "idle: device closed (written %llu frames, xruns %u)",
                     (unsigned long long)st.written, st.xruns);
            }
        } else {
            if (sink == SINK_FILE) {
                if (!f && !(f = fopen(sink_path, "wb"))) LOGW("snd", "cannot create %s", sink_path), sink = SINK_NULL;
                if (f) fwrite(buf, 4, PERIOD, f);
            } else if (sink == SINK_WAV && wav_f) {
                fwrite(buf, 4, PERIOD, wav_f);
                wav_frames += PERIOD;
                if (wav_frames % (PERIOD * 50) == 0) wav_header();   /* keep the header current (exit mid-sound) */
            }
            st.written += PERIOD;
            next += (uint64_t)PERIOD * 1000000000ull / SND_RATE;
            if (idle >= IDLE_CLOSE_PERIODS) {
                next = 0;
                if (f) fflush(f);
                if (wav_f) wav_header();
            }
        }
    }
    return NULL;
}

void snd_start(void)
{
    static int once;
    if (__atomic_exchange_n(&once, 1, __ATOMIC_ACQ_REL)) return;   /* thread F (stub) and the DSP LLE thread */
    const char *o = snd_opt ? snd_opt : "null";
    if (!strncmp(o, "alsa", 4)) {
        sink = SINK_ALSA;
        sink_path = o[4] == ':' ? o + 5 : "/dev/snd/pcmC0D0p";
    } else if (!strncmp(o, "file:", 5)) {
        sink = SINK_FILE;
        sink_path = o + 5;
    } else if (!strncmp(o, "wav:", 4)) {    /* WAV file, never a device (phone tests: nothing is played) */
        sink = SINK_WAV;
        sink_path = o + 4;
        if (!(wav_f = fopen(sink_path, "wb+"))) LOGW("snd", "cannot create %s", sink_path), sink = SINK_NULL;
        else { wav_header(); atexit(wav_atexit); }
    } else sink = SINK_NULL;
    __atomic_store_n(&started, 1, __ATOMIC_RELEASE);
    if (ipc_spawn("snd", snd_thread, NULL)) LOGW("snd", "cannot start the sound thread");
    else snd_started = 1;
    LOGI("snd", "sink %s%s%s", sink == SINK_ALSA ? "alsa " : sink == SINK_FILE ? "file " : sink == SINK_WAV ? "wav " : "null",
         sink_path ? sink_path : "", "");
}
