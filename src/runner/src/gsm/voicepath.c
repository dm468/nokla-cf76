/* voicepath.c — Nokia call audio on/off for the modem bridge (modem.h: modem_voice_path).
 * What the Qualcomm audio HAL does for USECASE_VOICEMMODE1_CALL: mixer routes (tools/phone/voice.sh, path in
 * EL71_VOICE_SH, default /data/local/el71n/voice.sh) + the two hostless PCMs of front end VoiceMMode1 (card 0
 * device 34, playback and capture) opened, configured 8000 Hz mono S16 (HAL pcm_config_voice_call) and started.
 * The msm voice driver then attaches the ADSP to the modem's voice session; no audio data passes through us.
 * Not verified with a live call yet. */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <spawn.h>
#include <unistd.h>
#include <pthread.h>
#include <sound/asound.h>
#include "log.h"
#include "modem.h"

static int fd_p = -1, fd_c = -1;

static void p_mask(struct snd_pcm_hw_params *p, int n, unsigned bit)
{
    struct snd_mask *m = &p->masks[n - SNDRV_PCM_HW_PARAM_FIRST_MASK];
    memset(m->bits, 0, sizeof m->bits);
    m->bits[bit >> 5] |= 1u << (bit & 31);
}
static void p_int(struct snd_pcm_hw_params *p, int n, unsigned v)
{
    struct snd_interval *i = &p->intervals[n - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];
    i->min = i->max = v;
    i->integer = 1;
}

static int voice_pcm_open(const char *path)
{
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { LOGW("voice", "%s: %s", path, strerror(errno)); return -1; }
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
    p_int(&hp, SNDRV_PCM_HW_PARAM_CHANNELS, 1);
    p_int(&hp, SNDRV_PCM_HW_PARAM_RATE, 8000);
    /* period/buffer left open: the msm voice FE wants >= 2048-byte periods (160-frame periods -> EINVAL, phone
     * 2026-12-09); HW_PARAMS picks the driver's own values */
    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) < 0) LOGW("voice", "%s: HW_PARAMS: %s (continuing)", path, strerror(errno));
    else LOGI("voice", "%s: period %u frames x %u", path, hp.intervals[SNDRV_PCM_HW_PARAM_PERIOD_SIZE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min,
              hp.intervals[SNDRV_PCM_HW_PARAM_PERIODS - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL].min);
    if (ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0 || ioctl(fd, SNDRV_PCM_IOCTL_START) < 0)
        LOGW("voice", "%s: PREPARE/START: %s", path, strerror(errno));
    return fd;
}

static void route(const char *what, const char *arg, const char *arg2)
{
    const char *sh = getenv("EL71_VOICE_SH");
    if (!sh) sh = "/data/local/el71n/voice.sh";
    if (access(sh, R_OK)) { LOGW("voice", "no %s: call audio route not set", sh); return; }
    /* posix_spawn (vfork-like): a fork() of the whole runner copied its page tables and stalled the guest for
     * ~0.3 s on the phone (TPU backlog full, L1 "slot set twice" SExit during the first live call, 2026-12-09) */
    pid_t p;
    char *argv[] = { (char *)"sh", (char *)sh, (char *)what, (char *)arg, (char *)arg2, NULL };
    extern char **environ;
    if (posix_spawn(&p, "/system/bin/sh", NULL, NULL, argv, environ) == 0) waitpid(p, NULL, 0);
}

/* EL71 in-call speech volume (DSP AFE_REG_UPDATE level: 2 / 5 / 9 / 13 / 17 seen for the 5 steps of the volume
 * dialog) -> codec digital volume (84 = 0 dB): +-3 dB per step around 0 dB, earpiece 76..90, loudspeaker 66..84
 * (the speaker never above 0 dB digital) */
int voice_volume_for_level(int level, bool speaker)
{
    int v = 84 + (level - 9) * 3 / 4;
    int lo = speaker ? 66 : 76, hi = speaker ? 84 : 90;
    if (speaker) v -= 6;
    return v < lo ? lo : v > hi ? hi : v;
}

/* one worker applies the wanted state in order: call audio on/off (modem thread), hands-free and volume (thread F,
 * from the DSP commands of EL71's audio path) — the script runs ~50 ms, never on thread F */
static pthread_mutex_t vmu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t vcv = PTHREAD_COND_INITIALIZER;
static bool want_on, want_hf, have_on, have_hf, started;
static int want_level = 9, have_vol = -1;

static void apply_on(bool on, bool hf)
{
    if (on && fd_p < 0) {
        route("on", hf ? "speaker" : "handset", NULL);
        fd_p = voice_pcm_open("/dev/snd/pcmC0D34p");
        fd_c = voice_pcm_open("/dev/snd/pcmC0D34c");
        LOGI("voice", "call audio on, %s (VoiceMMode1 hostless: playback %s, capture %s)", hf ? "LOUDSPEAKER" : "earpiece",
             fd_p >= 0 ? "ok" : "FAILED", fd_c >= 0 ? "ok" : "FAILED");
    } else if (!on && (fd_p >= 0 || fd_c >= 0)) {
        if (fd_c >= 0) { ioctl(fd_c, SNDRV_PCM_IOCTL_DROP); close(fd_c); }
        if (fd_p >= 0) { ioctl(fd_p, SNDRV_PCM_IOCTL_DROP); close(fd_p); }
        fd_p = fd_c = -1;
        route("off", NULL, NULL);
        LOGI("voice", "call audio off");
    }
}

static void *voice_worker(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&vmu);
    for (;;) {
        while (want_on == have_on && (!have_on || (want_hf == have_hf && voice_volume_for_level(want_level, want_hf) == have_vol)))
            pthread_cond_wait(&vcv, &vmu);
        bool on = want_on, hf = want_hf;
        int level = want_level;
        pthread_mutex_unlock(&vmu);
        if (on != have_on) {
            apply_on(on, hf);
            have_on = on;
            have_hf = hf;
            have_vol = -1;
        } else if (on && hf != have_hf) {
            route("route", hf ? "speaker" : "handset", NULL);
            LOGI("voice", "call audio -> %s (EL71 hands-free %s)", hf ? "LOUDSPEAKER" : "earpiece", hf ? "on" : "off");
            have_hf = hf;
            have_vol = -1;
        }
        if (on) {
            int v = voice_volume_for_level(level, hf);
            if (v != have_vol) {
                char b[8];
                snprintf(b, sizeof b, "%d", v);
                route("vol", b, hf ? "speaker" : "handset");
                LOGI("voice", "call volume: EL71 level %d -> digital volume %d (%s)", level, v, hf ? "loudspeaker" : "earpiece");
                have_vol = v;
            }
        }
        pthread_mutex_lock(&vmu);
    }
    return NULL;
}

static void voice_kick(void)
{
    if (!started) {
        pthread_t th;
        if (pthread_create(&th, NULL, voice_worker, NULL) == 0) { pthread_detach(th); started = true; }
    }
    pthread_cond_signal(&vcv);
}

void modem_voice_path(bool on)
{
    pthread_mutex_lock(&vmu);
    want_on = on;
    voice_kick();
    pthread_mutex_unlock(&vmu);
}

/* dev/dsp_audio.c: EL71's audio path / speech volume commands (any time; used while call audio is on) */
void gsm_audio_handsfree(bool on)
{
    pthread_mutex_lock(&vmu);
    if (want_hf != on) LOGI("voice", "EL71 hands-free %s%s", on ? "on" : "off", want_on ? "" : " (no call audio: remembered)");
    want_hf = on;
    if (started || want_on) voice_kick();
    pthread_mutex_unlock(&vmu);
}

void gsm_speech_volume(int level)
{
    pthread_mutex_lock(&vmu);
    if (want_level != level) LOGI("voice", "EL71 speech volume level %d", level);
    want_level = level;
    if (started || want_on) voice_kick();
    pthread_mutex_unlock(&vmu);
}
