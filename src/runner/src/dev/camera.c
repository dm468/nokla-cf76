/* dev/camera.c — EL71 camera: OmniVision OV965x sensor on I2C (SCCB 0x30 = 0x60/0x61) + CIF F7000000 (IRQ 138-140).
 *
 * Firmware side (EL71 sw45, PerCif driver A0602A64..A0603E98, sensor driver "sxga_omnivision_OV9650_eelit"):
 *   boot probes I2C 0x30 (OV965x: PID 0A=96, VER 0B=52) and 0x5D; the camera app then programs the sensor (~190 regs)
 *   and the CIF:  080/084 window origin, 088/08C input size (0x500 x 0x400 = SXGA), 070/074 scaler,
 *   020 control (bits 1-2 = mode, written 0x556 = start), 02C/030/034 Y/Cb/Cr output buffer (physical SDRAM),
 *   038 frame length (Y*3/2: YUV 4:2:0 planar), 028 status (bit 16 busy, polled by stop A0603A54),
 *   0A4 IMSC, 0A8 MIS (LISR A0602A64 reads it), 0AC ICR; IRQs 138/139/140 -> LISR -> HISR H_Cam A0602C3C:
 *   bit0 = start of frame (driver writes the NEXT buffer into 02C..038), bit1 = end of frame (descriptor -> client),
 *   bit2 = error.
 * Model: while 020 bits 1-2 != 0, every 1/fps s: latch 02C..038, raise bit0; 4 ms later write the frame (I420 planar,
 *   size derived from 038: 4:3 -> 256x192 for 0x12000) into the latched buffers and raise bit1.
 * Still (photo, OK in the camera): A051AD50 -> A060397C(1): 020 mode 1 (single), 048 = 0x500, 02C..038 = Y/Cb/Cr of a
 *   1280x1024 buffer, len 0x1E0000; one frame, then the model clears the 020 mode bits (HISR: mode 0 at end of frame ->
 *   descriptor type 2 "last") and the firmware JPEG-encodes it.  Every CIF output is YCbCr (viewfinder, still, video):
 *   the firmware's display merge tags such pixels 0x8D|Y|Cb|Cr and dif.c converts them (until 2026-12-08 the
 *   viewfinder was written as R/G/B, so video recording and the still preview showed false colours).
 *   Output width from 048 (viewfinder 0x100, still 0x500).
 * Frame source (env EL71_CAM): unset -> /data/local/el71n/camgrab if present, else a test pattern;
 *   "pattern" -> test pattern; a path -> that camgrab binary (tools/camgrab: Nokia camera through cameraserver,
 *   I420 frames on a pipe).  EL71_CAM_ROT (default 90) = rotation applied by camgrab, EL71_CAM_FPS (default 15,
 *   the real EL71's video frame rate; was 10).
 *   camgrab runs only while the EL71 camera captures (stopped 3 s after the last frame request).
 *   EL71_CAM_SRC=WxH camgrab preview size (default 640x480), EL71_CAM_LOG=1 logs every CIF register access.
 * Quality (2026-12-07): camgrab -H (framed stream) -S 2592x1944 (EL71_CAM_STILL, "0" = off): a photo (020 mode 1)
 *   sends 'S' -> launcher -> SIGUSR1 -> camgrab takes one full-sensor still; the end of the CIF frame waits (<= 3 s)
 *   for it.  Scaling: crop to the target aspect, area average down / bilinear up (was nearest / upscale of the
 *   480x384 crop of a 640x480 frame).  Camera YUV is full range: the still as is (JPEG = JFIF), viewfinder and video
 *   frames compressed to studio range.
 * Photo = the Nokia's JPEG (2026-12-11, EL71_CAM_FULL, default 1; el71.conf EL71_CAM_FULL=0 = the firmware's own
 *   encode as before): camgrab -J Q adds a JPEG stream of the still size (2592x1944), requested once the YUV still
 *   is out (the EL71's still is never delayed); the Nokia camera HAL encodes it (~0.6-1 s after the YUV still, no
 *   CPU cost for the runner) and rotates it like -r (EL71_CAM_ROT 90 -> 1944x2592).  The runner keeps it (full_store)
 *   for the CamAE encode start FUN_a0679944 (hle.tsv slot 320, hle_camae_snap_encode below): at the largest photo
 *   size (1280x1024, "Premium") in file mode the firmware's own file API writes the Nokia JPEG to the path CamAE made
 *   from the camera settings (Save to: My stuff 0:\Pictures or the card 4:\..., name img<Counter>), then CamAE's
 *   normal "encode finished" path runs.  So: one file per shot, the firmware's folder/name/numbering, both drives.
 *   Smaller sizes, Java's snapshot-to-buffer, no JPEG within FULL_WAIT_NS, an old camgrab (no -J: header mode is
 *   retried without it) or a failed write (FFS full) -> the firmware encodes its 1280x1024 YUV frame itself.
 *   Quality EL71_CAM_FULL_Q (default 95).  While that JPEG is due (<= 6 s after the shot) camgrab is not stopped.
 *   EL71_CAM_FULL_FILE=path: that JPEG file for every shot (tests without camgrab, e.g. qemu on the PC).
 * Video (020 bits 5-7 = 4, 0x996, QCIF 176x144): planar I420 into 02C/030/034.  On stop (0x990) the CIF finishes
 *   one more frame (HISR sees mode 0 -> "last frame" descriptor -> CamAE closes the stream) and 028 reads busy
 *   until its end is acknowledged (the stop routine A0603A54 polls it).  The AMR sound track: dsp_audio.c. */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <signal.h>
#include <errno.h>
#include <pthread.h>
#include <sys/wait.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/prctl.h>
#include <fcntl.h>
#include <time.h>
#include <stdatomic.h>
#include "dev.h"
#include "decode.h"
#include "log.h"
#include "irq.h"
#include "mem.h"
#include "timers.h"
#include "cpu_regs.h"
#include "sysregs.h"
#include "ipc.h"
#include "flashled.h"
#include "hle.h"

#define OV_ADDR 0x30
#define CIF_IRQ 138
/* camgrab capture size (EL71_CAM_SRC=WxH, default 640x480: the still is 1280x1024, the viewfinder 256x192) */
static int SRC_W = 640, SRC_H = 480;
#define DEFAULT_GRAB "/data/local/el71n/camgrab"

static struct {
    uint8_t regs[256];
    uint8_t reg;
    int wcycle;
    uint64_t nr, nw;
} ov;

static struct {
    uint32_t w[0x200 / 4];
    uint32_t ris;
    uint32_t lat[4];          /* latched 02C..038 at start of frame */
    bool running, in_frame;
    htimer_t *tick, *eof;
    uint64_t nr, nw, frames, last_req_ns;
    int fps, last_w, last_h;
    uint64_t still_seq0, still_req_ns;   /* still: src.still_seq when requested, request time */
    uint64_t busy_until;                 /* video stop: 028 busy until the last frame's end is acknowledged */
    uint64_t shot_still;                 /* src.still_seq of the Nokia still in the last CIF still frame, 0 = none */
} cif;

/* frame source */
static struct {
    const char *grab;          /* camgrab path or NULL = pattern */
    int rot;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    bool want;                 /* capture wanted (thread F sets) */
    uint8_t *frame;            /* latest I420 preview frame (after rotation: dims below) */
    int fw, fh;
    uint64_t nframes;
    /* stills (camgrab -H -S WxH): a full-resolution frame on request */
    int still_w, still_h;      /* requested camgrab still size (EL71_CAM_STILL, 0 = none) */
    uint8_t *still;            /* last still, I420 sw x sh (after rotation) */
    size_t still_cap;
    int sw, sh;
    uint64_t still_seq;        /* stills received */
    bool legacy;               /* camgrab without -H (an old binary): raw preview frames only */
    /* the Nokia's JPEG of each still (camgrab -J): the firmware saves it instead of its own encode (cam_jpeg_enc) */
    int full_q;                /* JPEG quality, 0 = off (EL71_CAM_FULL=0: the firmware encodes) */
    bool full_off;             /* camgrab rejected -J (old binary) */
    atomic_ullong full_due_ns; /* still requested at (host ns), 0 = no JPEG due */
    uint8_t *jpg;              /* last JPEG (under mu) */
    size_t jpg_len, jpg_cap;
    int jw, jh;                /* its size as camgrab reports it (before the HAL's rotation) */
    uint64_t jpg_still;        /* still_seq of the YUV still it belongs to (camgrab sends it right after that still) */
    uint64_t nfull;
} src = { .mu = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER };

/* ---------------------------------------------------------------- OV965x */
static int ov_start(void *o, bool rd) { ov.wcycle = 0; return 0; }
static void ov_stop(void *o) { ov.wcycle = 0; }
static uint8_t ov_recv(void *o)
{
    uint8_t v = ov.regs[ov.reg];
    LOGD("cam", "ov R %02x = %02x", ov.reg, v);
    ov.nr++;
    return v;
}
static int ov_send(void *o, uint8_t b)
{
    if (ov.wcycle++ == 0) { ov.reg = b; return 0; }
    LOGD("cam", "ov W %02x <- %02x", ov.reg, b);
    if (ov.reg == 0x12 && (b & 0x80)) {        /* COM7 soft reset */
        uint8_t keep[4] = { ov.regs[0x0A], ov.regs[0x0B], ov.regs[0x1C], ov.regs[0x1D] };
        memset(ov.regs, 0, sizeof ov.regs);
        ov.regs[0x0A] = keep[0]; ov.regs[0x0B] = keep[1]; ov.regs[0x1C] = keep[2]; ov.regs[0x1D] = keep[3];
        b &= 0x7F;
    }
    if (ov.reg != 0x0A && ov.reg != 0x0B && ov.reg != 0x1C && ov.reg != 0x1D) ov.regs[ov.reg] = b;
    ov.reg++;                                   /* SCCB auto-increment (harmless for single writes) */
    ov.nw++;
    return 0;
}
static const i2c_slave_ops_t ov_ops = { ov_start, ov_send, ov_recv, ov_stop };

static void ov_reset(void)
{
    memset(ov.regs, 0, sizeof ov.regs);
    ov.regs[0x0A] = 0x96; ov.regs[0x0B] = 0x52;   /* PID/VER: OV9650 */
    ov.regs[0x1C] = 0x7F; ov.regs[0x1D] = 0xA2;   /* MIDH/MIDL: OmniVision */
}

/* ---------------------------------------------------------------- frame source thread */
/* camgrab is started by a launcher process forked in cam_init, i.e. before the runner installs its seccomp filter
 * (--seccomp: filters are inherited across exec and would kill the bionic camgrab).  Protocol on a socketpair:
 * runner sends '1' -> launcher forks+execs camgrab with stdout = new pipe and passes the pipe's read end back
 * (SCM_RIGHTS); '0' -> launcher kills camgrab.  The launcher exits (killing camgrab) when the runner goes away. */
static int lsock = -1;

static void send_fd(int s, int fd)
{
    char b = 'F';
    struct iovec iov = { &b, 1 };
    union { struct cmsghdr h; char buf[CMSG_SPACE(sizeof(int))]; } u;
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = u.buf, .msg_controllen = sizeof u.buf };
    struct cmsghdr *c = CMSG_FIRSTHDR(&m);
    c->cmsg_level = SOL_SOCKET; c->cmsg_type = SCM_RIGHTS; c->cmsg_len = CMSG_LEN(sizeof(int));
    memcpy(CMSG_DATA(c), &fd, sizeof fd);
    sendmsg(s, &m, 0);
}
static int recv_fd(int s)
{
    char b;
    struct iovec iov = { &b, 1 };
    union { struct cmsghdr h; char buf[CMSG_SPACE(sizeof(int))]; } u;
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = u.buf, .msg_controllen = sizeof u.buf };
    if (recvmsg(s, &m, 0) <= 0) return -1;
    struct cmsghdr *c = CMSG_FIRSTHDR(&m);
    if (!c || c->cmsg_type != SCM_RIGHTS) return -1;
    int fd; memcpy(&fd, CMSG_DATA(c), sizeof fd);
    return fd;
}

static void launcher_main(int s)
{
    pid_t child = -1;
    char sz[32], rot[16], ssz[32], jq[8];
    snprintf(sz, sizeof sz, "%dx%d", SRC_W, SRC_H);
    snprintf(rot, sizeof rot, "%d", src.rot);
    snprintf(ssz, sizeof ssz, "%dx%d", src.still_w, src.still_h);
    snprintf(jq, sizeof jq, "%d", src.full_q);
    signal(SIGPIPE, SIG_IGN);
    for (;;) {
        char c;
        ssize_t r = read(s, &c, 1);
        if (r == 1 && c == 'S') {                  /* still request -> camgrab SIGUSR1 */
            if (child > 0) kill(child, SIGUSR1);
            continue;
        }
        if (child > 0 && (r <= 0 || c == '0' || c == '1' || c == '2' || c == '3')) {
            kill(child, SIGTERM);
            for (int i = 0; i < 40 && waitpid(child, NULL, WNOHANG) != child; i++) usleep(50000);
            kill(child, SIGKILL); waitpid(child, NULL, 0);
            child = -1;
        }
        if (r <= 0) _exit(0);
        /* '1' = header mode (+ stills, + full-size JPEG if src.full_q), '3' = the same without -J, '2' = legacy raw */
        if (c != '1' && c != '2' && c != '3') continue;
        int p[2];
        if (pipe(p)) { send_fd(s, -1); continue; }
        child = fork();
        if (child == 0) {
            dup2(p[1], 1);
            for (int fd = 3; fd < 1024; fd++) close(fd);
            if (c == '2') execl(src.grab, src.grab, "-s", sz, "-r", rot, "-k", "3", (char *)NULL);
            else if (src.still_w && c == '1' && src.full_q)
                execl(src.grab, src.grab, "-s", sz, "-r", rot, "-k", "3", "-H", "-S", ssz, "-J", jq, (char *)NULL);
            else if (src.still_w) execl(src.grab, src.grab, "-s", sz, "-r", rot, "-k", "3", "-H", "-S", ssz, (char *)NULL);
            else execl(src.grab, src.grab, "-s", sz, "-r", rot, "-k", "3", "-H", (char *)NULL);
            _exit(127);
        }
        close(p[1]);
        send_fd(s, p[0]);
        close(p[0]);
    }
}

static int launcher_start(void)
{
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv)) return -1;
    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        sigset_t all; sigemptyset(&all); sigprocmask(SIG_SETMASK, &all, NULL);
        struct sigaction sa = { .sa_handler = SIG_DFL };
        for (int i = 1; i < 32; i++) if (i != SIGKILL && i != SIGSTOP) sigaction(i, &sa, NULL);
        prctl(PR_SET_PDEATHSIG, SIGTERM);
        for (int fd = 3; fd < 1024; fd++) if (fd != sv[1]) close(fd);
        launcher_main(sv[1]);
        _exit(0);
    }
    close(sv[1]);
    lsock = sv[0];
    LOGI("cam", "camgrab launcher pid %d", pid);
    return 0;
}

static int grab_spawn(int *rfd)
{
    if (lsock < 0 || write(lsock, src.legacy ? "2" : src.full_off ? "3" : "1", 1) != 1) return -1;
    int fd = recv_fd(lsock);
    if (fd < 0) return -1;
    *rfd = fd;
    LOGI("cam", "camgrab started: %s -s %dx%d -r %d%s%s", src.grab, SRC_W, SRC_H, src.rot,
         src.legacy ? " (legacy: no stills)" : src.still_w ? ", stills on request" : "",
         !src.legacy && src.still_w && src.full_q && !src.full_off ? " + full-size JPEG" : "");
    return 0;
}
static void grab_kill(void) { if (lsock >= 0) (void)!write(lsock, "0", 1); }

/* ---------------------------------------------------------------- the Nokia JPEG (camgrab -J) */
#define FULL_WAIT_NS 6000000000ull
static bool full_pending(void)
{
    uint64_t t = atomic_load(&src.full_due_ns);
    return t && host_now_ns() - t < FULL_WAIT_NS;
}
/* a kind-2 frame: keep it for the firmware's encode call (cam_jpeg_enc below); it belongs to the last YUV still */
static void full_store(const uint8_t *j, size_t n, int w, int h)
{
    uint64_t req = atomic_load(&src.full_due_ns);
    pthread_mutex_lock(&src.mu);
    if (src.jpg_cap < n) {
        free(src.jpg);
        src.jpg = malloc(n);
        src.jpg_cap = src.jpg ? n : 0;
    }
    if (src.jpg) {
        memcpy(src.jpg, j, n);
        src.jpg_len = n;
        src.jw = w, src.jh = h;
        src.jpg_still = src.still_seq;
        src.nfull++;
    }
    pthread_mutex_unlock(&src.mu);
    LOGI("cam", "Nokia JPEG %dx%d %zu KB for still %llu (%llu ms after the shot)", w, h, n >> 10,
         (unsigned long long)src.still_seq, req ? (unsigned long long)((host_now_ns() - req) / 1000000) : 0ull);
}
static void grab_still(void) { if (lsock >= 0 && !src.legacy && src.still_w) (void)!write(lsock, "S", 1); }

static bool read_full(int fd, void *b, size_t n)
{
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, (uint8_t *)b + got, n - got);
        if (r <= 0) return false;
        got += (size_t)r;
    }
    return true;
}

static void *src_thread(void *arg)
{
    size_t fsz = (size_t)SRC_W * SRC_H * 3 / 2;
    uint8_t *tmp = malloc(fsz), *stmp = NULL;
    size_t stmp_cap = 0;
    for (;;) {
        pthread_mutex_lock(&src.mu);
        while (!src.want) pthread_cond_wait(&src.cv, &src.mu);
        pthread_mutex_unlock(&src.mu);
        int fd = -1;
        if (grab_spawn(&fd)) { LOGW("cam", "camgrab spawn failed: %s", strerror(errno)); sleep(5); continue; }
        uint64_t n0 = src.nframes, s0 = src.still_seq, f0 = src.nfull;
        bool w = true;
        for (;;) {
            uint32_t hd[4] = { 0x31464743u, (uint32_t)src.fw, (uint32_t)src.fh, 0 };
            if (!src.legacy && !read_full(fd, hd, sizeof hd)) break;
            if (hd[0] != 0x31464743u) {
                /* an old camgrab ignores -H? (it exits with a usage message instead: 0 frames, see below) */
                LOGW("cam", "camgrab: bad frame header %08x: switching to legacy raw frames", hd[0]);
                src.legacy = true;
                break;
            }
            size_t n = (size_t)hd[1] * hd[2] * 3 / 2;
            if (hd[3] == 2) {                       /* full-size JPEG of the still (-J): u32 length + JPEG */
                uint32_t jl = 0;
                if (!read_full(fd, &jl, 4) || jl < 4 || jl > (32u << 20)) break;
                uint8_t *jb = malloc(jl);
                if (!jb) break;
                if (!read_full(fd, jb, jl)) { free(jb); break; }
                full_store(jb, jl, (int)hd[1], (int)hd[2]);
                free(jb);
                atomic_store(&src.full_due_ns, 0);
                continue;
            }
            if (hd[3] == 1) {                       /* still */
                if (hd[1] < 16 || hd[2] < 16 || hd[1] > 4096 || hd[2] > 4096) break;
                if (stmp_cap < n) { free(stmp); stmp = malloc(n); stmp_cap = stmp ? n : 0; }
                if (!stmp || !read_full(fd, stmp, n)) break;
                pthread_mutex_lock(&src.mu);
                if (src.still_cap < n) { free(src.still); src.still = malloc(n); src.still_cap = src.still ? n : 0; }
                if (src.still) {
                    memcpy(src.still, stmp, n);
                    src.sw = (int)hd[1], src.sh = (int)hd[2];
                    src.still_seq++;
                }
                pthread_mutex_unlock(&src.mu);
                LOGI("cam", "Nokia still %ux%u received", hd[1], hd[2]);
                flashled_hold_for_still(0);
                continue;
            }
            if (n != fsz) { LOGW("cam", "camgrab frame %ux%u, expected %dx%d", hd[1], hd[2], src.fw, src.fh); break; }
            if (!read_full(fd, tmp, fsz)) break;
            pthread_mutex_lock(&src.mu);
            memcpy(src.frame, tmp, fsz);
            if (src.nframes++ == n0) LOGI("cam", "first Nokia camera frame");
            w = src.want;
            pthread_mutex_unlock(&src.mu);
            if (!w) break;
        }
        if (w && src.nframes == n0 && src.still_seq == s0 && !src.legacy && src.full_q && src.still_w && !src.full_off) {
            /* nothing at all: an old camgrab rejects -J (usage, exit 2) -> retry without */
            LOGW("cam", "camgrab gave no frames with -J: retrying without the full-size JPEG");
            src.full_off = true;
        } else if (w && src.nframes == n0 && src.still_seq == s0 && !src.legacy) {
            /* nothing at all: an old camgrab rejects -H/-S (usage, exit 2) -> retry without */
            LOGW("cam", "camgrab gave no frames in header mode: retrying in legacy mode (no stills)");
            src.legacy = true;
        } else LOGI("cam", "camgrab stream ended");
        close(fd);
        grab_kill();
        LOGI("cam", "camgrab stopped (%llu frames, %llu stills, %llu full-size JPEG)", (unsigned long long)(src.nframes - n0),
             (unsigned long long)(src.still_seq - s0), (unsigned long long)(src.nfull - f0));
        sleep(1);
    }
    return NULL;
}

/* ---------------------------------------------------------------- frame production */
static bool diag;
static bool cam_log;           /* EL71_CAM_LOG=1: every CIF register write at info level */
/* Resample one plane: crop the source centred to the destination aspect, then scale with a proper filter:
 * downscaling = area average (box filter over the exact source footprint, no aliasing), upscaling = bilinear.
 * Separable, 16.16 / Q14 fixed point.  (The old code took the nearest source pixel for the viewfinder.) */
typedef struct { int i0, n; uint16_t w[64]; } taps_t;   /* source start, count, Q14 weights */
static taps_t *make_taps(int sn, int s0, int cn, int dn)
{
    taps_t *t = malloc(sizeof(taps_t) * (size_t)dn);
    if (!t) return NULL;
    double sc = (double)cn / dn;
    for (int j = 0; j < dn; j++) {
        taps_t *tp = &t[j];
        if (sc > 1.0 && sc < 63.0) {           /* box: source interval [a, b) */
            double a = j * sc, b = a + sc;
            int i0 = (int)a, i1 = (int)(b - 1e-9);
            if (i1 >= cn) i1 = cn - 1;
            tp->i0 = s0 + i0;
            tp->n = i1 - i0 + 1;
            int sum = 0;
            for (int k = 0; k < tp->n; k++) {
                double lo = i0 + k > a ? i0 + k : a, hi = i0 + k + 1 < b ? i0 + k + 1 : b;
                int wv = (int)((hi - lo) / sc * 16384.0 + 0.5);
                tp->w[k] = (uint16_t)wv;
                sum += wv;
            }
            tp->w[0] = (uint16_t)(tp->w[0] + 16384 - sum);
        } else {                                /* bilinear, pixel centres aligned */
            double x = (j + 0.5) * sc - 0.5;
            if (x < 0) x = 0;
            int i = (int)x;
            if (i >= cn - 1) { tp->i0 = s0 + cn - 1; tp->n = 1; tp->w[0] = 16384; continue; }
            int f = (int)((x - i) * 16384.0 + 0.5);
            tp->i0 = s0 + i;
            tp->n = 2;
            tp->w[0] = (uint16_t)(16384 - f);
            tp->w[1] = (uint16_t)f;
        }
        if (tp->i0 + tp->n > sn) tp->n = sn - tp->i0;
    }
    return t;
}
static void scale_plane(const uint8_t *s, int sw, int sh, uint8_t *d, int dw, int dh)
{
    int cw = sw, ch = sh;
    if ((int64_t)sw * dh > (int64_t)sh * dw) cw = (int)((int64_t)sh * dw / dh); else ch = (int)((int64_t)sw * dh / dw);
    int x0 = (sw - cw) / 2, y0 = (sh - ch) / 2;
    taps_t *tx = make_taps(sw, x0, cw, dw), *ty = make_taps(sh, y0, ch, dh);
    uint16_t *row = malloc(sizeof(uint16_t) * (size_t)dw * (size_t)ch);   /* horizontally filtered rows, x 64 */
    if (!tx || !ty || !row) { free(tx); free(ty); free(row); memset(d, 128, (size_t)dw * dh); return; }
    for (int y = 0; y < ch; y++) {
        const uint8_t *sr = s + (size_t)(y0 + y) * sw;
        uint16_t *o = row + (size_t)y * dw;
        for (int i = 0; i < dw; i++) {
            const taps_t *t = &tx[i];
            uint32_t acc = 0;
            for (int k = 0; k < t->n; k++) acc += (uint32_t)sr[t->i0 + k] * t->w[k];
            o[i] = (uint16_t)((acc + 128) >> 8);          /* value x 64 */
        }
    }
    for (int j = 0; j < dh; j++) {
        const taps_t *t = &ty[j];
        uint8_t *o = d + (size_t)j * dw;
        for (int i = 0; i < dw; i++) {
            uint32_t acc = 0;
            for (int k = 0; k < t->n; k++) acc += (uint32_t)row[(size_t)(t->i0 - y0 + k) * dw + i] * t->w[k];
            uint32_t v = (acc + (1u << 19)) >> 20;
            o[i] = (uint8_t)(v > 255 ? 255 : v);
        }
    }
    free(tx); free(ty); free(row);
}

static void cif_update_irq(void) { irq_set(CIF_IRQ, (cif.ris & cif.w[0xA4 / 4] & 7) ? 1 : 0); }

/* output layout (EL71_CAM_FMT): packed 4:2:2 (byte order yuyv/uyvy/yvyu/vyuy) w x len/(2w), or i420 planar */
static int out_fmt = 5;        /* 0 = i420, 1 = yuyv, 2 = uyvy, 3 = yvyu, 4 = vyuy, 5 = cif (see below) */
static int out_w = 256;
static int fmt2;            /* EL71_CAM_FMT2: format after 4 s (layout experiments) */

static void pattern(uint8_t *f, int w, int h, uint64_t n)
{
    /* I420 test card: grey ramp, red square top-left, blue top-right, green bottom-left, white disc in the centre,
     * a dark bar moving down */
    uint8_t *Y = f, *U = f + w * h, *V = U + w * h / 4;
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            int y = 40 + i * 160 / w, u = 128, v = 128;
            int dx = i - w / 2, dy = j - h / 2, r = h / 5;
            if (i < w / 5 && j < h / 4) { y = 81; u = 90; v = 240; }
            else if (i >= w - w / 5 && j < h / 4) { y = 41; u = 240; v = 110; }
            else if (i < w / 5 && j >= h - h / 4) { y = 145; u = 54; v = 34; }
            else if (dx * dx + dy * dy < r * r) y = 235;
            if ((int)((j + n * 3) % h) < 4) y = 16;
            Y[j * w + i] = y;
            if (!(i & 1) && !(j & 1)) { U[(j / 2) * (w / 2) + i / 2] = u; V[(j / 2) * (w / 2) + i / 2] = v; }
        }
}

static void write_frame(void)
{
    uint32_t ya = cif.lat[0], ua = cif.lat[1], va = cif.lat[2], len = cif.lat[3];
    int w, h;
    uint32_t ow = cif.w[0x48 / 4];          /* output line length (0x100 viewfinder, 0x500 still) */
    /* 020 bits 5-7 = output format: 2 = the viewfinder / still layout (CIF 4:2:0 line pairs, see below), 4 = video
     * recording: plain planar I420 into 02C/030/034 (Cb = Y + w*h, Cr = Cb + w*h/4; QCIF 176x144, len 0x9480) */
    int ofmt = (cif.w[0x20 / 4] >> 5) & 7;
    bool still = ((cif.w[0x20 / 4] >> 1) & 3) == 1;
    int ofs = ofmt == 4 && out_fmt == 5 ? 0 : out_fmt;     /* layout written */
    if (ofs == 0 || ofs == 5) {
        uint32_t ysz = len * 2 / 3;
        if (ow >= 16 && ow <= 2048 && !(ow & 15) && ysz % ow == 0 && ysz / ow >= 16) { w = ow; h = ysz / ow; }
        else {
            h = 1; while ((h + 1) * (h + 1) * 4 / 3 <= (int)ysz) h++;
            h &= ~1; w = ysz / h;
        }
    } else { w = out_w; h = len / 2 / w; }
    if (!ya || w < 16 || h < 16 || !mem_writable(ya, ofs == 0 ? (uint32_t)(w * h) : len) ||
        (ofs == 0 && (!mem_writable(ua, w * h / 4) || !mem_writable(va, w * h / 4)))) {
        if (log_once(0xCA10000000ull)) LOGW("cam", "bad frame buffers %08x %08x %08x len %x", ya, ua, va, len);
        return;
    }
    if (cif.frames == 0 || (w != cif.last_w || h != cif.last_h))
        LOGI("cam", "%s CIF frame: %dx%d %s (020 fmt %d%s) Y %08x Cb %08x Cr %08x len %x", cif.frames ? "new size" : "first",
             w, h, (const char *[]){ "i420", "yuyv", "uyvy", "yvyu", "vyuy", "cif420" }[ofs], ofmt, still ? ", still" : "",
             ya, ua, va, len);
    cif.last_w = w; cif.last_h = h;
    if (still) cif.shot_still = 0;
    /* source I420 frame at w x h */
    static uint8_t *f; static size_t fs;
    size_t need = (size_t)w * h * 3 / 2;
    if (fs < need) { free(f); f = malloc(need); fs = need; }
    if (src.grab && (src.nframes || (still && src.still_seq))) {
        pthread_mutex_lock(&src.mu);
        int sw = src.fw, sh = src.fh;
        const uint8_t *s = src.frame;
        if (still && src.still_seq > cif.still_seq0) {    /* the full-resolution still taken for this shot */
            sw = src.sw, sh = src.sh, s = src.still;
            cif.shot_still = src.still_seq;
            LOGI("cam", "still from the Nokia %dx%d frame", sw, sh);
        } else if (still) LOGW("cam", "no Nokia still in time: still from the %dx%d preview frame", sw, sh);
        scale_plane(s, sw, sh, f, w, h);
        scale_plane(s + sw * sh, sw / 2, sh / 2, f + w * h, w / 2, h / 2);
        scale_plane(s + sw * sh * 5 / 4, sw / 2, sh / 2, f + w * h * 5 / 4, w / 2, h / 2);
        pthread_mutex_unlock(&src.mu);
    } else if (diag) {   /* EL71_CAM=diag: Y = row index for 4 s, then column index; chroma neutral */
        for (int i = 0; i < w * h; i++) f[i] = cif.frames < 40 ? (uint8_t)(i / w) : (uint8_t)(i % w);
        memset(f + w * h, 128, (size_t)w * h / 2);
    } else pattern(f, w, h, cif.frames);
    if (src.grab && !still) {
        /* viewfinder (fmt 2) and video (fmt 4): studio-range YCbCr (Y 16..235, C 16..240).  The video encoder works
         * in studio range, and the display converts the firmware's YCbCr-tagged pixels with the studio-range
         * BT.601 matrix (dif.c yuv_tag); the camera gives full range.  The still stays full range (JPEG = JFIF). */
        for (int i = 0; i < w * h; i++) f[i] = (uint8_t)(16 + (f[i] * 219 + 127) / 255);
        for (int i = w * h; i < w * h * 3 / 2; i++) f[i] = (uint8_t)(128 + ((f[i] - 128) * 224) / 255);
    }
    if (ofs == 5) {
        /* CIF native 4:2:0 layout (inverse of the firmware's in-place converter A0603E98): per line pair k,
         * 3*w bytes = Y line 2k, then for every 16 pixels: 16 Y of line 2k+1, 8 Cb, 8 Cr (chroma row k) */
        uint8_t *d = (uint8_t *)(uintptr_t)ya;
        const uint8_t *U = f + w * h, *V = U + w * h / 4;
        for (int k = 0; k < h / 2; k++) {
            uint8_t *o = d + (size_t)k * 3 * w;
            memcpy(o, f + (size_t)(2 * k) * w, w);
            o += w;
            for (int c = 0; c < w / 16; c++, o += 32) {
                memcpy(o, f + (size_t)(2 * k + 1) * w + c * 16, 16);
                memcpy(o + 16, U + (size_t)k * (w / 2) + c * 8, 8);
                memcpy(o + 24, V + (size_t)k * (w / 2) + c * 8, 8);
            }
        }
    } else if (ofs == 0) {
        memcpy((void *)(uintptr_t)ya, f, (size_t)w * h);
        memcpy((void *)(uintptr_t)ua, f + w * h, (size_t)w * h / 4);
        memcpy((void *)(uintptr_t)va, f + w * h * 5 / 4, (size_t)w * h / 4);
    } else {
        static const uint8_t ord[5][4] = { { 0 }, { 0, 1, 0, 2 }, { 1, 0, 2, 0 }, { 0, 2, 0, 1 }, { 2, 0, 1, 0 } };
        const uint8_t *o = ord[(fmt2 && cif.frames >= 40) ? fmt2 : out_fmt];
        uint8_t *d = (uint8_t *)(uintptr_t)ya;
        const uint8_t *U = f + w * h, *V = U + w * h / 4;
        for (int j = 0; j < h; j++)
            for (int i = 0; i < w; i += 2) {
                uint8_t y0 = f[j * w + i], y1 = f[j * w + i + 1];
                uint8_t c[3] = { 0, U[(j / 2) * (w / 2) + i / 2], V[(j / 2) * (w / 2) + i / 2] };
                uint8_t *p = d + (size_t)j * w * 2 + i * 2;
                int yi = 0;
                for (int k = 0; k < 4; k++) p[k] = o[k] == 0 ? (yi++ ? y1 : y0) : c[o[k]];
            }
    }
    cif.frames++;
}

static void set_want(bool w)
{
    if (!src.grab) return;
    pthread_mutex_lock(&src.mu);
    if (src.want != w) { src.want = w; pthread_cond_signal(&src.cv); }
    pthread_mutex_unlock(&src.mu);
}

static void eof_cb(void *o)
{
    if (!cif.in_frame) return;
    if (((cif.w[0x20 / 4] >> 1) & 3) == 1 && src.grab && !src.legacy && src.still_w && src.still_seq == cif.still_seq0 &&
        host_now_ns() - cif.still_req_ns < 3000000000ull) {
        htimer_mod_in(cif.eof, 20000000ull);   /* still: wait (<= 3 s) for the full-resolution Nokia frame */
        return;
    }
    cif.in_frame = false;
    write_frame();
    if (((cif.w[0x20 / 4] >> 1) & 3) == 1) {
        /* mode 1 = single (still) capture: one frame, then the CIF goes idle (020 mode bits -> 0).  The HISR reads
         * the mode at end of frame: 0 -> descriptor type 2 with "last frame" set -> the camera client takes the
         * still (snapshot: A051AD50 -> A060397C(1), 1280x1024 into 02C..038, len 0x1E0000) */
        cif.w[0x20 / 4] &= ~6u;
        cif.running = false;
        LOGI("cam", "CIF still frame done (%dx%d), back to idle", cif.last_w, cif.last_h);
        flashled_hold_for_still(0);
    }
    cif.ris |= 2;
    cif_update_irq();
}

static void tick_cb(void *o)
{
    uint64_t now = host_now_ns();
    if (!cif.running) {
        if (src.want && now - cif.last_req_ns > 3000000000ull && !full_pending()) set_want(false);
        if (!src.want) htimer_stop(cif.tick);
        return;
    }
    cif.last_req_ns = now;
    set_want(true);
    if (cif.in_frame) return;
    memcpy(cif.lat, &cif.w[0x2C / 4], sizeof cif.lat);
    cif.in_frame = true;
    cif.ris |= 1;
    cif_update_irq();
    /* frame start = the flash sync input of GPTU0 T2 (photo with flash: the firmware takes the still only after
     * its GPTU0 SRC7 "start" interrupt, see dev/gptu.c) */
    gptu0_camera_vsync();
    htimer_mod_in(cif.eof, 4000000ull);
}

static void cif_ctrl(uint32_t v)
{
    bool run = (v & 6) != 0;
    if (run == cif.running) return;
    bool was_video = ((cif.w[0x20 / 4] >> 5) & 7) == 4;   /* 020 already holds v: format bits are kept on stop */
    cif.running = run;
    LOGI("cam", "CIF %s (020=%08x, in %ux%u, out Y %08x len %x) pc=%08x", run ? "start" : "stop", v,
         cif.w[0x88 / 4], cif.w[0x8C / 4], cif.w[0x2C / 4], cif.w[0x38 / 4], bus_cur_pc);
    if (run) htimer_periodic(cif.tick, 1000000000ull / cif.fps);
    else if (was_video) {
        /* video recording stopped (020 = 0x990): the CIF finishes the frame it is capturing, and the HISR sees mode 0
         * at that end of frame -> descriptor type 2 "last frame" -> the camera driver closes the video stream.
         * Without it the encoder waits for the end of the stream and the video is not saved ("An error occurred!") */
        if (!cif.in_frame) {
            memcpy(cif.lat, &cif.w[0x2C / 4], sizeof cif.lat);
            cif.in_frame = true;
            cif.ris |= 1;
            cif_update_irq();
        }
        htimer_mod_in(cif.eof, 4000000ull);
        /* the stop routine A0603A54 polls 028 bit 16 (<= 0.5 s) before it takes the buffers back: stay busy until
         * the HISR has the last frame, else the camera driver's callback is already gone */
        cif.busy_until = host_now_ns() + 300000000ull;
        LOGI("cam", "video stop: last frame");
    } else cif.in_frame = false;
}

/* ---------------------------------------------------------------- CIF registers */
static uint32_t cif_read(void *o, uint32_t off, unsigned size)
{
    uint32_t a = off & ~3u, v = cif.w[a / 4];
    switch (a) {
    case CIF_ID: v = 0xF052C012; break;
    case 0x28:                                             /* bit 16 busy: only while the last video frame ends */
        v &= ~0x10000u;
        if (cif.busy_until && host_now_ns() < cif.busy_until) v |= 0x10000u;
        break;
    case 0xA8: v = cif.ris & cif.w[0xA4 / 4]; break;       /* masked status */
    }
    cif.nr++;
    if (cam_log && a != 0xA8) LOGI("cam", "cif R %03x = %08x pc=%08x lr=%08x", a, v, bus_cur_pc, bus_cur_lr);
    return size == 4 ? v : (v >> ((off & 3) * 8)) & (size == 2 ? 0xFFFF : 0xFF);
}
static void cif_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    uint32_t a = off & ~3u;
    if (size != 4) {
        uint32_t sh = (off & 3) * 8, m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
        val = (cif.w[a / 4] & ~m) | ((val << sh) & m);
    }
    cif.nw++;
    if (cam_log) LOGI("cam", "cif W %03x <- %08x pc=%08x lr=%08x", a, val, bus_cur_pc, bus_cur_lr);
    else LOGD("cam", "cif W %03x <- %08x pc=%08x", a, val, bus_cur_pc);
    if (a == 0xAC) {
        if ((val & 2) && (cif.ris & 2)) cif.busy_until = 0;   /* end of the last frame taken: the CIF is idle */
        cif.ris &= ~val; cif_update_irq(); return;
    }
    uint32_t old = cif.w[a / 4];
    cif.w[a / 4] = val;
    if (a == 0x20 && ((val >> 1) & 3) == 1 && ((old >> 1) & 3) != 1 && cif.in_frame) {
        /* single mode set while a continuous frame is being captured (photo with flash: the firmware writes the still
         * buffers + 0x542 from its GPTU0 "flash frame started" interrupt, dev/gptu.c): that frame was latched with
         * the viewfinder buffers; the CIF takes the still from the next frame start with the new registers */
        cif.in_frame = false;
        htimer_stop(cif.eof);
        LOGI("cam", "single mode during a frame: still from the next frame");
    }
    if (a == 0x20 && ((val >> 1) & 3) == 1 && ((old >> 1) & 3) != 1 && src.grab) {
        /* single-frame mode (photo: 0x544 -> 0x542): ask camgrab for a full-resolution Nokia frame */
        cif.still_seq0 = src.still_seq;
        cif.still_req_ns = host_now_ns();
        if (lsock >= 0 && !src.legacy && src.still_w && src.full_q && !src.full_off) atomic_store(&src.full_due_ns, cif.still_req_ns);
        grab_still();
        if (!src.legacy && src.still_w) flashled_hold_for_still(1);   /* flash photo: Nokia LED on for the still */
    }
    if (a == 0x20) cif_ctrl(val);
    if (a == 0xA4) cif_update_irq();
}
static const mmio_ops_t cif_ops = { cif_read, cif_write };

/* ---------------------------------------------------------------- photo JPEG: the Nokia's instead of the firmware's
 * Firmware path of a photo (2026-12-11): CIF still -> ADDCAMERA process 0x3402 (msg 0x18A7, FUN_a04b9674) -> CamAE's
 * callback FUN_a06797b8 (CamAE_DataDeliveryCallback4Snapshot) stores the YUV frame in the CamAE state A8E37548
 * (+0x194 buffer, +0x198 length) -> E_CAM_RESP_TAKESNAPSHOT (FUN_a05c8e74) -> FUN_a0679fc0 -> FUN_a0679944 =
 * the encode start: an OBS object (FUN_a0cdc19c), input = the YUV frame (Obs_SetInput_Memory), output size from
 * A085486C[+0x13A id] +0x3C/+0x3E (id 0 = 1280x1024 .. 3 = 160x120, 4 = 240x320 wallpaper), output FILE = the WSHDR
 * path at +0x16C (FUN_a0cd97ac; the app has made it from the camera settings: 0:\ or 4:\ folder, imgNNN.jpg), then
 * Obs_Start (0x8006 = pending, snapshot state 3).  OBS writes the file in the background and calls back FUN_a0679d70
 * (event 3, "finished": response {0x12, id, 0, 100} to the app, OBS destroyed, YUV frame freed, CamAE state 1).
 * +0x174 empty = TakeSnapshot2Buffer (Java): memory output, untouched here.
 * hle.tsv slot 320 replaces FUN_a0679944.  At the largest photo size, in file mode, with a Nokia JPEG of this shot
 * (camgrab -J, EL71_CAM_FULL) it writes that JPEG through the firmware's own file API instead: open(+0x16C path,
 * W|Create|Truncate|BIN) FUN_a056e6b4 (WSHDR), write (swilib 0x0C) in 64 KB pieces from a staging buffer malloc'd from
 * the firmware heap (the card driver SExits on buffers outside SDRAM), close (0x0D); then snapshot state 3 (FUN_a0679738) and a tail call of the "finished" callback FUN_a0679d70, i.e.
 * the same completion as after an OBS encode.  The Nokia JPEG is waited for in guest NU_Sleep steps
 * (<= FULL_WAIT_NS after the shot; the firmware keeps running).  Each guest call returns to runtime slot JE_SLOT,
 * which re-enters A0679944 (the stub again, phase kept in je).  Everything else (smaller sizes, buffer mode,
 * EL71_CAM_FULL=0, no Nokia JPEG in time, old camgrab, open/write error) replays the stock entry (push {r4, lr};
 * sub sp, sp, #0x18; continue at A067994C): the firmware encodes the 1280x1024 YUV frame itself (a failed write is
 * truncated and rewritten by it).  (The older OBS back-ends FUN_a04bed64/FUN_a04bec44, table A8D8700C, are not
 * used by the camera application.) */
#define CAMAE       0xA8E37548u        /* CamAE state (literal at A0679778) */
#define JE_ENTRY    0xA0679944u        /* ARM: push {r4, lr}; sub sp, sp, #0x18 */
#define JE_SIZES    0xA085486Cu        /* + id * 12: +0x3C u16 width, +0x3E height */
#define FW_NU_SLEEP 0xA009CD50u        /* ARM (HLE'd entry) */
#define FW_WOPEN    0xA056E6B4u        /* ARM: (WSHDR *path, flags, mode, u32 *err) -> handle */
#define FW_SETSTATE 0xA0679738u        /* ARM: CamAE_SetSnapshotState(n) */
#define FW_FINISHED 0xA0679D70u        /* ARM: OBS event 3 callback of the snapshot encode */
#define SWILIB_PTR  0xA8F6A490u        /* ElfPack RAM library table (0 = flash A0074000) */
#define SWILIB_FLASH 0xA0074000u
#define FW_MALLOC   0xA0092F51u        /* Thumb, type 2: NULL when out of memory (no MemSysOutOfMemory panic) */
#define FW_MFREE    0xA0092F93u        /* Thumb */
#define JE_CHUNK    0x10000u           /* staging buffer: malloc(JE_CHUNK + 16) from the firmware heap (the card driver
                                        * refuses buffers outside SDRAM: SExit A0546520 in T_FS); err word at +JE_CHUNK */
#define JE_SLOT     441                /* runtime slot (free: gpu 420..422, mmc_fs 430, gsmhle 470/471) */
enum { JE_IDLE, JE_WAIT, JE_MALLOC, JE_OPEN, JE_WRITE, JE_CLOSE, JE_MFREE, JE_DONE };
static struct {
    int phase;
    uint32_t lr, res, h, buf;
    bool failed;
    size_t off, n;
    uint64_t t0, tw;
    uint8_t *file;                     /* EL71_CAM_FULL_FILE: a JPEG file used as every shot's Nokia JPEG (PC tests) */
    size_t file_len;
    uint64_t n_nokia, n_stock;
} je;

static uint32_t g32(uint32_t a) { return *(volatile uint32_t *)(uintptr_t)a; }
static void je_guest_call(cpu_regs_t *r, uint32_t fn, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3, int phase)
{
    je.phase = phase;
    r->r[0] = a0; r->r[1] = a1; r->r[2] = a2; r->r[3] = a3;
    r->r[14] = hle_slot_addr(JE_SLOT);
    r->r[15] = fn & ~1u;
    r->cpsr = (r->cpsr & ~CPSR_T) | (fn & 1 ? CPSR_T : 0);
}
static void je_resume(cpu_regs_t *r)
{
    je.res = r->r[0];
    r->r[14] = je.lr;
    r->r[15] = JE_ENTRY;
    r->cpsr &= ~CPSR_T;
}
static void je_stock(cpu_regs_t *r, const char *why)
{
    if (why) LOGI("cam", "photo: firmware encoder (%s)", why);
    je.phase = JE_IDLE;
    je.n_stock++;
    uint32_t sp = r->r[13] - 8;                            /* push {r4, lr} */
    *(uint32_t *)(uintptr_t)sp = r->r[4];
    *(uint32_t *)(uintptr_t)(sp + 4) = r->r[14];
    r->r[13] = sp - 0x18;                                  /* sub sp, sp, #0x18 */
    r->r[15] = JE_ENTRY + 8;
    r->cpsr &= ~CPSR_T;
}
static uint32_t swilib(unsigned n)
{
    uint32_t t = mem_readable(SWILIB_PTR, 4) ? g32(SWILIB_PTR) : 0;
    if (!t || !mem_readable(t + 4 * n, 4)) t = SWILIB_FLASH;
    return g32(t + 4 * n);
}
/* WSHDR (+0 u16 *body: body[0] = length, then UTF-16) -> UTF-8 for the log */
static void ws_str(uint32_t ws, char *o, size_t max)
{
    size_t k = 0;
    uint32_t b = mem_readable(ws, 4) ? g32(ws) : 0;
    unsigned n = b && mem_readable(b, 2) ? *(uint16_t *)(uintptr_t)b : 0;
    for (unsigned i = 1; i <= n && mem_readable(b + 2 * i, 2) && k + 4 < max; i++) {
        unsigned c = *(uint16_t *)(uintptr_t)(b + 2 * i);
        if (c < 0x80) o[k++] = (char)c;
        else if (c < 0x800) { o[k++] = (char)(0xC0 | c >> 6); o[k++] = (char)(0x80 | (c & 0x3F)); }
        else { o[k++] = (char)(0xE0 | c >> 12); o[k++] = (char)(0x80 | ((c >> 6) & 0x3F)); o[k++] = (char)(0x80 | (c & 0x3F)); }
    }
    o[k] = 0;
}
static const uint8_t *je_jpeg(size_t *n)       /* the Nokia JPEG of this shot (src.mu held by the caller) */
{
    if (je.file) { *n = je.file_len; return je.file; }
    /* a JPEG that came with a still taken after this shot's request (also when the YUV still was too late for the
     * CIF frame: the EL71 then previews the scaled-up viewfinder frame, but the file is still the Nokia's) */
    if (src.jpg_len && src.jpg_still > cif.still_seq0) { *n = src.jpg_len; return src.jpg; }
    *n = 0;
    return NULL;
}
static void hle_camae_snap_encode(cpu_regs_t *r)
{
    static bool bound;
    if (!bound) { bound = true; hle_bind_fn(JE_SLOT, (void *)je_resume, 0, "<cam jpeg return>"); }
    uint64_t now = host_now_ns();
    uint32_t path = g32(CAMAE + 0x16C), err = je.buf + JE_CHUNK, data = je.buf;
    char ps[256];
    switch (je.phase) {
    case JE_IDLE: {
        /* a new encode: the Nokia JPEG only in file mode, at the largest size, for a still the Nokia took */
        if (!src.full_q) { je_stock(r, NULL); return; }
        uint32_t name = g32(CAMAE + 0x174), id = *(uint8_t *)(uintptr_t)(CAMAE + 0x13A);
        uint16_t w = id < 5 ? *(uint16_t *)(uintptr_t)(JE_SIZES + id * 12 + 0x3C) : 0;
        uint16_t h = id < 5 ? *(uint16_t *)(uintptr_t)(JE_SIZES + id * 12 + 0x3E) : 0;
        if (!mem_readable(name, 4) || !g32(name) || !mem_readable(g32(name), 2) || !*(uint16_t *)(uintptr_t)g32(name)) {
            je_stock(r, "buffer mode");
            return;
        }
        if (w != 1280 || h != 1024) {
            LOGI("cam", "photo %ux%u (size id %u): firmware encoder", w, h, id);
            je_stock(r, NULL);
            return;
        }
        if (!je.file && (!src.grab || src.legacy || src.full_off || !src.still_w)) {
            je_stock(r, !src.grab ? "no camgrab" : "camgrab without -J");
            return;
        }
        if (!mem_readable(path, 4)) { je_stock(r, "no path"); return; }
        je.lr = r->r[14];
        je.t0 = now;
    }   /* fall through */
    case JE_WAIT: {
        size_t n;
        pthread_mutex_lock(&src.mu);
        je_jpeg(&n);
        pthread_mutex_unlock(&src.mu);
        if (!n) {
            uint64_t t = atomic_load(&src.full_due_ns);
            if (!t || now - t > FULL_WAIT_NS) { je_stock(r, "no Nokia JPEG in time"); return; }
            je_guest_call(r, FW_NU_SLEEP, 11, 0, 0, 0, JE_WAIT);   /* ~50 ms (4.615 ms ticks), then look again */
            return;
        }
        je.n = n;
        je.off = 0;
        je.tw = now;
        je.failed = false;
        je_guest_call(r, FW_MALLOC, JE_CHUNK + 16, 0, 0, 0, JE_MALLOC);
        return;
    }
    case JE_MALLOC:
        je.buf = je.res;
        if (!je.buf || !mem_writable(je.buf, JE_CHUNK + 16)) { je_stock(r, "no firmware memory for the staging buffer"); return; }
        err = je.buf + JE_CHUNK;
        *(uint32_t *)(uintptr_t)err = 0;
        je_guest_call(r, FW_WOPEN, path, 0x0001u | 0x0100u | 0x0200u | 0x8000u, 0x180u, err, JE_OPEN);
        return;
    case JE_OPEN:
    case JE_WRITE: {
        if (je.phase == JE_OPEN) {
            je.h = je.res;
            if ((int32_t)je.h < 0 || g32(err)) {
                ws_str(path, ps, sizeof ps);
                LOGW("cam", "photo: open %s failed (%d, err %u)", ps, (int)je.h, g32(err));
                je.failed = true;
                je_guest_call(r, FW_MFREE, je.buf, 0, 0, 0, JE_MFREE);
                return;
            }
        } else if (je.res != (uint32_t)(je.n - je.off < JE_CHUNK ? je.n - je.off : JE_CHUNK) || g32(err)) {
            LOGW("cam", "photo: write at %zu failed (%d, err %u): closing", je.off, (int)je.res, g32(err));
            je.failed = true;
            je_guest_call(r, swilib(0x0D), je.h, err, 0, 0, JE_CLOSE);
            return;
        } else je.off += je.res;
        if (je.off < je.n) {
            size_t k = je.n - je.off < JE_CHUNK ? je.n - je.off : JE_CHUNK, n;
            pthread_mutex_lock(&src.mu);
            const uint8_t *j = je_jpeg(&n);
            if (j && n == je.n) memcpy((void *)(uintptr_t)data, j + je.off, k);
            pthread_mutex_unlock(&src.mu);
            if (!j || n != je.n) {                       /* (cannot happen: the next still comes after this encode) */
                je.failed = true;
                je_guest_call(r, swilib(0x0D), je.h, err, 0, 0, JE_CLOSE);
                return;
            }
            *(uint32_t *)(uintptr_t)err = 0;
            je_guest_call(r, swilib(0x0C), je.h, data, (uint32_t)k, err, JE_WRITE);
            return;
        }
        *(uint32_t *)(uintptr_t)err = 0;
        je_guest_call(r, swilib(0x0D), je.h, err, 0, 0, JE_CLOSE);
        return;
    }
    case JE_CLOSE:
        je_guest_call(r, FW_MFREE, je.buf, 0, 0, 0, JE_MFREE);
        return;
    case JE_MFREE:
        ws_str(path, ps, sizeof ps);
        if (je.failed) { je_stock(r, "open/write failed"); return; }
        je.n_nokia++;
        LOGI("cam", "photo %s: Nokia JPEG %dx%d %zu KB written by the firmware (waited %llu ms, wrote in %llu ms)", ps,
             je.file ? 0 : src.jw, je.file ? 0 : src.jh, je.n >> 10, (unsigned long long)((je.tw - je.t0) / 1000000),
             (unsigned long long)((now - je.tw) / 1000000));
        atomic_store(&src.full_due_ns, 0);
        je_guest_call(r, FW_SETSTATE, 3, 0, 0, 0, JE_DONE);  /* as after Obs_Start: "encoding" */
        return;
    case JE_DONE:
    default:
        /* the OBS "finished" callback as a tail call: it returns to FUN_a0679944's caller */
        je.phase = JE_IDLE;
        r->r[0] = r->r[1] = r->r[2] = r->r[3] = 0;
        r->r[14] = je.lr;
        r->r[15] = FW_FINISHED;
        r->cpsr &= ~CPSR_T;
        return;
    }
}
HLE_STUB("camae_snap_encode", hle_camae_snap_encode, 0);

static void cam_fini(void)
{
    LOGI("cam", "ov965x: %llu reads, %llu writes; cif %llu reads, %llu writes, %llu frames; source %s, %llu frames",
         (unsigned long long)ov.nr, (unsigned long long)ov.nw, (unsigned long long)cif.nr, (unsigned long long)cif.nw,
         (unsigned long long)cif.frames, src.grab ? src.grab : "pattern", (unsigned long long)src.nframes);
    if (je.n_nokia || je.n_stock)
        LOGI("cam", "photos: %llu saved from the Nokia JPEG, %llu by the firmware encoder", (unsigned long long)je.n_nokia,
             (unsigned long long)je.n_stock);
    grab_kill();
}

static int cam_init(void)
{
    ov_reset();
    const char *e = getenv("EL71_CAM");
    struct stat st;
    if (!e) src.grab = stat(DEFAULT_GRAB, &st) == 0 ? DEFAULT_GRAB : NULL;
    else if (!strcmp(e, "pattern") || !*e) src.grab = NULL;
    else if (!strcmp(e, "diag")) { src.grab = NULL; diag = true; }
    else src.grab = e;
    cam_log = getenv("EL71_CAM_LOG") && atoi(getenv("EL71_CAM_LOG"));
    src.rot = getenv("EL71_CAM_ROT") ? atoi(getenv("EL71_CAM_ROT")) : 90;
    cif.fps = getenv("EL71_CAM_FPS") ? atoi(getenv("EL71_CAM_FPS")) : 15;
    if (cif.fps < 1 || cif.fps > 30) cif.fps = 15;
    if ((e = getenv("EL71_CAM_FMT"))) {
        static const char *const nm[] = { "i420", "yuyv", "uyvy", "yvyu", "vyuy", "cif420" };
        for (int i = 0; i < 6; i++) if (!strcmp(e, nm[i])) out_fmt = i;
        if ((e = getenv("EL71_CAM_FMT2"))) for (int i = 1; i < 5; i++) if (!strcmp(e, nm[i])) fmt2 = i;
    }
    if (getenv("EL71_CAM_W")) out_w = atoi(getenv("EL71_CAM_W")) & ~1;
    src.still_w = 2592, src.still_h = 1944;   /* the Nokia 2780 sensor's full size (camgrab lists the YUV sizes) */
    if ((e = getenv("EL71_CAM_STILL"))) {
        int w = 0, h = 0;
        if (sscanf(e, "%dx%d", &w, &h) == 2 && w >= 64 && h >= 48 && w <= 4096 && h <= 4096) src.still_w = w & ~15, src.still_h = h & ~15;
        else src.still_w = src.still_h = 0;    /* "0" / "off": stills from the preview stream */
    }
    /* full-size JPEG copy of each photo: EL71_CAM_FULL=0 off; EL71_CAM_FULL_Q quality (default 95) */
    src.full_q = (e = getenv("EL71_CAM_FULL")) && *e && !atoi(e) ? 0 : 95;
    if (src.full_q && (e = getenv("EL71_CAM_FULL_Q")) && atoi(e) >= 1 && atoi(e) <= 100) src.full_q = atoi(e);
    if (!src.still_w) src.full_q = 0;
    if ((e = getenv("EL71_CAM_FULL_FILE")) && *e && src.full_q) {   /* tests without camgrab: this JPEG for every shot */
        FILE *f = fopen(e, "rb");
        long n = -1;
        if (f && !fseek(f, 0, SEEK_END) && (n = ftell(f)) > 4 && n < (16l << 20) && !fseek(f, 0, SEEK_SET) &&
            (je.file = malloc((size_t)n)) && fread(je.file, 1, (size_t)n, f) == (size_t)n) je.file_len = (size_t)n;
        else { free(je.file); je.file = NULL; LOGW("cam", "EL71_CAM_FULL_FILE %s: not readable", e); }
        if (f) fclose(f);
        if (je.file) LOGI("cam", "photo JPEG for every shot: %s (%ld KB)", e, n >> 10);
    }
    if ((e = getenv("EL71_CAM_SRC"))) {
        int w = 0, h = 0;
        if (sscanf(e, "%dx%d", &w, &h) == 2 && w >= 64 && h >= 48 && w <= 1920 && h <= 1440) { SRC_W = w & ~15; SRC_H = h & ~15; }
    }
    src.fw = (src.rot == 90 || src.rot == 270) ? SRC_H : SRC_W;
    src.fh = (src.rot == 90 || src.rot == 270) ? SRC_W : SRC_H;
    src.frame = calloc(1, (size_t)SRC_W * SRC_H * 3 / 2);
    cif.tick = htimer_new("cif", tick_cb, NULL);
    cif.eof = htimer_new("cif-eof", eof_cb, NULL);
    if (src.grab && launcher_start()) { LOGW("cam", "no camgrab launcher"); src.grab = NULL; }
    if (src.grab && ipc_spawn("cam", src_thread, NULL)) { LOGW("cam", "no source thread"); src.grab = NULL; }
    LOGI("cam", "camera: OV965x @%02x, CIF model, source %s", OV_ADDR, src.grab ? src.grab : "test pattern");
    mmio_unmap(PMB8876_CIF_BASE);   /* plain register file from misc_periph.c */
    if (mmio_map(PMB8876_CIF_BASE, 0x200, &cif_ops, NULL, "cif")) return -1;
    return i2c_attach(OV_ADDR, &ov_ops, NULL, "ov965x");
}

EL71_DEVICE(camera, .init = cam_init, .fini = cam_fini, .prio = 110);
