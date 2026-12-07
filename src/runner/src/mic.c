/* mic.c — EL71 microphone from the host (snd.h: --mic).
 *
 * The EL71 records through the AFE ADC: the DSP starts the AFE transmit side (BCON MODE|TXSTART, 8 or 16 kHz) and
 * reads the lower AFE ring (dsplle/p_afe.c afe_transmit_sample -> afe_mic_next).  Only --dsp=lle runs that DSP
 * code.  The stub DSP's voice recorder (dev/dsp_audio.c, AMR encoder on the host) switches it the same way
 * (mic_afe_state(8000) at the recorder start, 0 at its stop) and pops the live ring (pmb887x_afe_mic_pop).
 * Privacy: the host device is opened only while the AFE transmit side is on (= EL71 records or is in a call path),
 * and closed again as soon as it stops.
 *   --mic alsa[:/dev/snd/pcmC0D0c]   Nokia microphone (raw ALSA ioctls, 48 kHz mono S16 -> ADC rate); the route
 *                                    (handset mic -> MultiMedia1 capture) is switched by `sh $EL71_MIC_SH micon|micoff`
 *                                    around the capture when EL71_MIC_SH is set (tools/phone/snd.sh)
 *   --mic file:PATH                  raw s16le mono at the ADC rate (8 kHz), looped; taken at DSP pace (PC tests)
 *   --mic none (default)             silence
 *   EL71_MIC_GAIN_DB (default 12)    digital gain on the ALSA samples
 * Thread "mic": device open/close and reads; the DSP thread calls mic_afe_state() and pops samples. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <sys/syscall.h>
#include <linux/futex.h>
#include <sound/asound.h>
#include "snd.h"
#include "log.h"
#include "ipc.h"

const char *mic_opt;

size_t pmb887x_afe_mic_push(const int16_t *samples, size_t count);   /* dsplle/p_afe.c */

static enum { MIC_NONE, MIC_ALSA, MIC_FILE } mode;
static const char *path;
static volatile uint32_t want_rate;     /* 0 = AFE transmit off */
static volatile int started;
static int16_t *fbuf;                   /* MIC_FILE */
static size_t fcount, fpos;
static struct { uint64_t opens, frames, pushed, dropped; unsigned xruns, errors; } st;

static void route(const char *what)
{
    const char *sh = getenv("EL71_MIC_SH");
    if (!sh || !*sh) return;
    pid_t p = fork();
    if (p == 0) {
        int fd = open("/dev/null", O_RDWR);
        if (fd >= 0) { dup2(fd, 0); dup2(fd, 1); dup2(fd, 2); }
        execl("/system/bin/sh", "sh", sh, what, (char *)NULL);
        execl("/bin/sh", "sh", sh, what, (char *)NULL);
        _exit(127);
    }
    if (p > 0) waitpid(p, NULL, 0);
}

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

#define CAP_RATE 48000u
#define CAP_PERIOD 960u                  /* 20 ms */

static int cap_open(void)
{
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { LOGW("mic", "cannot open %s: %s", path, strerror(errno)); return -1; }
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
    p_int(&hp, SNDRV_PCM_HW_PARAM_FRAME_BITS, 16);
    p_int(&hp, SNDRV_PCM_HW_PARAM_CHANNELS, 1);
    p_int(&hp, SNDRV_PCM_HW_PARAM_RATE, CAP_RATE);
    p_int(&hp, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, CAP_PERIOD);
    p_int(&hp, SNDRV_PCM_HW_PARAM_PERIODS, 4);
    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) < 0) {
        LOGW("mic", "%s: HW_PARAMS 48000/1/S16 failed: %s", path, strerror(errno));
        close(fd);
        return -1;
    }
    struct snd_pcm_sw_params sp;
    memset(&sp, 0, sizeof sp);
    sp.period_step = 1;
    sp.avail_min = CAP_PERIOD;
    sp.start_threshold = 1;
    sp.stop_threshold = CAP_PERIOD * 4;
    sp.boundary = CAP_PERIOD * 4;
    while (sp.boundary * 2 <= 0x7FFFFFFFu - CAP_PERIOD * 4) sp.boundary *= 2;
    ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sp);
    if (ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0 || ioctl(fd, SNDRV_PCM_IOCTL_START) < 0) {
        LOGW("mic", "%s: PREPARE/START failed: %s", path, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static void *mic_thread(void *arg)
{
    static int16_t in[CAP_PERIOD], out[CAP_PERIOD];
    int fd = -1;
    double gdb = getenv("EL71_MIC_GAIN_DB") ? atof(getenv("EL71_MIC_GAIN_DB")) : 12.0;
    double g = 256.0;                            /* no libm in the static build: 1 dB steps */
    for (double d = gdb; d >= 1.0; d -= 1.0) g *= 1.1220185;
    for (double d = gdb; d <= -1.0; d += 1.0) g *= 0.8912509;
    int32_t gain = (int32_t)g;
    int32_t acc = 0, dc = 0;
    unsigned phase = 0, n_acc = 0;
    for (;;) {
        uint32_t rate = __atomic_load_n(&want_rate, __ATOMIC_ACQUIRE);
        if (!rate) {
            if (fd >= 0) {
                close(fd);
                fd = -1;
                route("micoff");
                LOGI("mic", "closed (frames %llu, pushed %llu, dropped %llu, xruns %u)", (unsigned long long)st.frames,
                     (unsigned long long)st.pushed, (unsigned long long)st.dropped, st.xruns);
            }
            syscall(SYS_futex, &want_rate, FUTEX_WAIT_PRIVATE, 0, NULL, NULL, 0);
            continue;
        }
        if (fd < 0) {
            /* hold-off: the DSP also switches the ADC side on for ~0.1 s around voice-band playback (AMR); only a
             * transmit side that stays on (a recording) opens the microphone */
            struct timespec ho = { 0, 300000000 };
            nanosleep(&ho, NULL);
            if (!__atomic_load_n(&want_rate, __ATOMIC_ACQUIRE)) continue;
            route("micon");
            fd = cap_open();
            if (fd < 0) {
                route("micoff");
                st.errors++;
                struct timespec ts = { 1, 0 };   /* retry while EL71 keeps recording */
                nanosleep(&ts, NULL);
                continue;
            }
            st.opens++;
            LOGI("mic", "%s open: 48000 Hz mono -> AFE %u Hz, gain %.1f dB", path, rate, gdb);
            acc = 0, n_acc = 0, phase = 0;
        }
        struct snd_xferi x = { .buf = in, .frames = CAP_PERIOD };
        if (ioctl(fd, SNDRV_PCM_IOCTL_READI_FRAMES, &x) < 0) {
            if (errno == EPIPE) { st.xruns++; ioctl(fd, SNDRV_PCM_IOCTL_PREPARE); ioctl(fd, SNDRV_PCM_IOCTL_START); continue; }
            if (errno == EINTR) continue;
            LOGW("mic", "read failed: %s; closing", strerror(errno));
            close(fd);
            fd = -1;
            route("micoff");
            st.errors++;
            continue;
        }
        st.frames += (uint64_t)x.result;
        /* 48 kHz -> rate (8000 / 16000): box average over 48000/rate samples, DC removed, gain */
        unsigned div = CAP_RATE / rate, k = 0;
        if (!div) div = 1;
        for (unsigned i = 0; i < (unsigned)x.result; i++) {
            dc += (in[i] * 256 - dc) >> 10;          /* slow DC tracker (x256) */
            acc += in[i];
            if (++n_acc == div) {
                int32_t v = (acc * 256 / (int32_t)div - dc) / 256;
                v = (v * gain) >> 8;
                out[k++] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
                acc = 0, n_acc = 0;
            }
        }
        (void)phase;
        size_t pushed = pmb887x_afe_mic_push(out, k);
        st.pushed += pushed;
        st.dropped += k - pushed;
    }
    return NULL;
}

/* DSP thread (lock held): the AFE transmit side switched; rate 0 = off */
void mic_afe_state(unsigned rate)
{
    static unsigned last;
    if (rate == last) return;
    last = rate;
    LOGI("mic", "AFE ADC %s%s (%u Hz), mic %s", rate ? "on" : "off", "", rate,
         mode == MIC_ALSA ? path : mode == MIC_FILE ? "file" : "none");
    if (mode != MIC_ALSA) return;
    if (!started) {
        started = 1;
        if (ipc_spawn("mic", mic_thread, NULL)) LOGW("mic", "cannot start the mic thread");
    }
    __atomic_store_n(&want_rate, rate, __ATOMIC_RELEASE);
    syscall(SYS_futex, &want_rate, FUTEX_WAKE_PRIVATE, 1, NULL, NULL, 0);
}

/* DSP thread: next sample from --mic file: (1) or nothing (0: the AFE takes the live ring / silence) */
int mic_file_next(int16_t *v)
{
    if (mode != MIC_FILE || !fcount) return 0;
    *v = fbuf[fpos];
    fpos = (fpos + 1) % fcount;
    return 1;
}

void mic_init(void)
{
    const char *o = mic_opt ? mic_opt : "none";
    if (!strncmp(o, "alsa", 4)) {
        mode = MIC_ALSA;
        path = o[4] == ':' ? o + 5 : "/dev/snd/pcmC0D0c";
    } else if (!strncmp(o, "file:", 5)) {
        FILE *f = fopen(o + 5, "rb");
        if (!f) { LOGW("mic", "cannot open %s", o + 5); return; }
        fseek(f, 0, SEEK_END);
        long n = ftell(f) / 2;
        fseek(f, 0, SEEK_SET);
        fbuf = malloc((size_t)(n > 0 ? n : 1) * 2);
        fcount = fbuf && n > 0 ? fread(fbuf, 2, (size_t)n, f) : 0;
        fclose(f);
        mode = MIC_FILE;
        LOGI("mic", "file %s: %zu samples", o + 5, fcount);
    } else mode = MIC_NONE;
}
