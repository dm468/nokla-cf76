/* snd.c — host sound sink (snd.h): SPSC ring of 48 kHz stereo S16 frames filled by thread F (snd_push, linear
 * resampling), drained by thread "snd" into a raw ALSA PCM device (no libtinyalsa: plain ioctls, static build),
 * a raw file, or nowhere (null sink, real-time paced).  The device is opened on the first sound and closed after
 * ~0.4 s of silence, so it is held only while EL71 plays something. */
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

#define RING_FRAMES (1u << 15)          /* 0.68 s */
#define PERIOD 960u                     /* 20 ms */
#define PERIODS 4u
#define IDLE_CLOSE_PERIODS 20u          /* 0.4 s of silence -> close the device */

static int16_t ring[RING_FRAMES * 2];
static volatile uint32_t ring_w, ring_r;   /* frame counters; F writes ring_w, snd writes ring_r */
static snd_stats_t st;
static volatile uint32_t sleeping;
static int started;
static enum { SINK_NULL, SINK_ALSA, SINK_FILE, SINK_WAV } sink;
static FILE *wav_f;                     /* SINK_WAV: header rewritten on idle and at exit */
static uint64_t wav_frames;
static const char *sink_path;

/* resampler state (thread F) */
static struct { unsigned rate, ch; uint32_t pos; int32_t prev[2]; } rs;

const snd_stats_t *snd_get_stats(void) { return &st; }
unsigned snd_fill_frames(void) { return ring_w - ring_r; }

void snd_push(const int16_t *pcm, unsigned frames, unsigned ch, unsigned rate, unsigned gain_q15)
{
    if (!started || !frames) return;
    if (ch < 1 || ch > 2) ch = 1;
    if (rate < 4000 || rate > 96000) rate = 8000;
    if (rate != rs.rate || ch != rs.ch) { rs.rate = rate; rs.ch = ch; rs.pos = 0; rs.prev[0] = rs.prev[1] = 0; }
    uint32_t step = (uint32_t)(((uint64_t)rate << 16) / SND_RATE);
    uint32_t w = ring_w, room = RING_FRAMES - (w - ring_r);
    while ((rs.pos >> 16) < frames) {
        unsigned i = rs.pos >> 16, f = rs.pos & 0xFFFF;
        int32_t o[2];
        for (unsigned c = 0; c < 2; c++) {
            unsigned cc = c < ch ? c : 0;
            int32_t a = i ? pcm[(i - 1) * ch + cc] : rs.prev[cc], b = pcm[i * ch + cc];
            int32_t v = a + (int32_t)(((int64_t)(b - a) * f) >> 16);
            v = (int32_t)(((int64_t)v * gain_q15) >> 15);
            o[c] = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
        }
        if (room) {
            ring[(w & (RING_FRAMES - 1)) * 2] = (int16_t)o[0];
            ring[(w & (RING_FRAMES - 1)) * 2 + 1] = (int16_t)o[1];
            w++, room--;
            st.pushed++;
        } else st.dropped++;
        rs.pos += step;
    }
    rs.pos -= frames << 16;
    for (unsigned c = 0; c < ch; c++) rs.prev[c] = pcm[(frames - 1) * ch + c];
    if (ch == 1) rs.prev[1] = rs.prev[0];
    __atomic_store_n(&ring_w, w, __ATOMIC_RELEASE);
    if (__atomic_exchange_n(&sleeping, 0, __ATOMIC_ACQ_REL))   /* signal-handler safe wake-up (thread F traps) */
        syscall(SYS_futex, &ring_w, FUTEX_WAKE_PRIVATE, 1, NULL, NULL, 0);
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

static void *snd_thread(void *arg)
{
    static int16_t buf[PERIOD * 2];
    int fd = -1;
    FILE *f = NULL;
    unsigned idle = 0;
    uint64_t next = 0;
    for (;;) {
        uint32_t r = ring_r, avail = __atomic_load_n(&ring_w, __ATOMIC_ACQUIRE) - r;
        bool active = (sink == SINK_ALSA && fd >= 0) || (sink != SINK_ALSA && next);
        if (!avail && !active) {            /* idle: sleep until a push */
            uint32_t seen = r;
            __atomic_store_n(&sleeping, 1, __ATOMIC_SEQ_CST);
            if (__atomic_load_n(&ring_w, __ATOMIC_SEQ_CST) == seen) {
                struct timespec ts = { 1, 0 };
                syscall(SYS_futex, &ring_w, FUTEX_WAIT_PRIVATE, seen, &ts, NULL, 0);
            }
            idle = 0;
            continue;
        }
        unsigned n = avail < PERIOD ? avail : PERIOD;
        for (unsigned i = 0; i < n; i++) {
            buf[i * 2] = ring[((r + i) & (RING_FRAMES - 1)) * 2];
            buf[i * 2 + 1] = ring[((r + i) & (RING_FRAMES - 1)) * 2 + 1];
        }
        if (n < PERIOD) {                   /* underflow of the ring: pad with silence */
            memset(buf + n * 2, 0, (PERIOD - n) * 4);
            st.silence += PERIOD - n;
        }
        __atomic_store_n(&ring_r, r + n, __ATOMIC_RELEASE);
        idle = n ? 0 : idle + 1;
        if (sink == SINK_ALSA) {
            if (fd < 0) {
                fd = alsa_open();
                if (fd < 0) {
                    if (log_once(0x534E440000000000ull | (unsigned)st.open_err))
                        LOGW("snd", "cannot open %s: %s (sound dropped)", sink_path, strerror(st.open_err));
                    __atomic_store_n(&ring_r, __atomic_load_n(&ring_w, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
                    struct timespec ts = { 0, 200000000 };
                    nanosleep(&ts, NULL);
                    continue;
                }
                st.opens++;
                LOGI("snd", "%s open: 48000 Hz, 2 ch, S16_LE, period %u x %u", sink_path, PERIOD, PERIODS);
            }
            if (alsa_write(fd, buf, PERIOD) < 0) {
                LOGW("snd", "write failed: %s; closing", strerror(errno));
                close(fd);
                fd = -1;
                continue;
            }
            if (idle >= IDLE_CLOSE_PERIODS) {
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
            }
            st.written += PERIOD;
            /* real-time pacing like a device */
            uint64_t t = now_ns();
            if (!next) {                    /* test knob EL71_SND_OPEN_MS: a device that needs time to open (ALSA) */
                static long open_ms = -1;
                if (open_ms < 0) { const char *e = getenv("EL71_SND_OPEN_MS"); open_ms = e ? atol(e) : 0; }
                if (open_ms > 0) {
                    struct timespec ts = { open_ms / 1000, (open_ms % 1000) * 1000000L };
                    nanosleep(&ts, NULL);
                    t = now_ns();
                }
            }
            if (!next || t > next + 100000000ull) next = t;
            next += (uint64_t)PERIOD * 1000000000ull / SND_RATE;
            if (next > t) {
                struct timespec ts = { (time_t)((next - t) / 1000000000ull), (long)((next - t) % 1000000000ull) };
                nanosleep(&ts, NULL);
            }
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
    if (started) return;
    started = 1;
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
    if (ipc_spawn("snd", snd_thread, NULL)) LOGW("snd", "cannot start the sound thread");
    LOGI("snd", "sink %s%s%s", sink == SINK_ALSA ? "alsa " : sink == SINK_FILE ? "file " : sink == SINK_WAV ? "wav " : "null",
         sink_path ? sink_path : "", "");
}
