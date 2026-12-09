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

static void route(const char *what)
{
    const char *sh = getenv("EL71_VOICE_SH");
    if (!sh) sh = "/data/local/el71n/voice.sh";
    if (access(sh, R_OK)) { LOGW("voice", "no %s: call audio route not set", sh); return; }
    /* posix_spawn (vfork-like): a fork() of the whole runner copied its page tables and stalled the guest for
     * ~0.3 s on the phone (TPU backlog full, L1 "slot set twice" SExit during the first live call, 2026-12-09) */
    pid_t p;
    char *argv[] = { (char *)"sh", (char *)sh, (char *)what, NULL };
    extern char **environ;
    if (posix_spawn(&p, "/system/bin/sh", NULL, NULL, argv, environ) == 0) waitpid(p, NULL, 0);
}

void modem_voice_path(bool on)
{
    if (on && fd_p < 0) {
        route("on");
        fd_p = voice_pcm_open("/dev/snd/pcmC0D34p");
        fd_c = voice_pcm_open("/dev/snd/pcmC0D34c");
        LOGI("voice", "call audio on (VoiceMMode1 hostless: playback %s, capture %s)", fd_p >= 0 ? "ok" : "FAILED",
             fd_c >= 0 ? "ok" : "FAILED");
    } else if (!on && (fd_p >= 0 || fd_c >= 0)) {
        if (fd_c >= 0) { ioctl(fd_c, SNDRV_PCM_IOCTL_DROP); close(fd_c); }
        if (fd_p >= 0) { ioctl(fd_p, SNDRV_PCM_IOCTL_DROP); close(fd_p); }
        fd_p = fd_c = -1;
        route("off");
        LOGI("voice", "call audio off");
    }
}
