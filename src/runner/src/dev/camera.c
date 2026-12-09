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
    char sz[32], rot[16], ssz[32];
    snprintf(sz, sizeof sz, "%dx%d", SRC_W, SRC_H);
    snprintf(rot, sizeof rot, "%d", src.rot);
    snprintf(ssz, sizeof ssz, "%dx%d", src.still_w, src.still_h);
    signal(SIGPIPE, SIG_IGN);
    for (;;) {
        char c;
        ssize_t r = read(s, &c, 1);
        if (r == 1 && c == 'S') {                  /* still request -> camgrab SIGUSR1 */
            if (child > 0) kill(child, SIGUSR1);
            continue;
        }
        if (child > 0 && (r <= 0 || c == '0' || c == '1' || c == '2')) {
            kill(child, SIGTERM);
            for (int i = 0; i < 40 && waitpid(child, NULL, WNOHANG) != child; i++) usleep(50000);
            kill(child, SIGKILL); waitpid(child, NULL, 0);
            child = -1;
        }
        if (r <= 0) _exit(0);
        if (c != '1' && c != '2') continue;      /* '1' = header mode (+ stills), '2' = legacy raw frames */
        int p[2];
        if (pipe(p)) { send_fd(s, -1); continue; }
        child = fork();
        if (child == 0) {
            dup2(p[1], 1);
            for (int fd = 3; fd < 1024; fd++) close(fd);
            if (c == '2') execl(src.grab, src.grab, "-s", sz, "-r", rot, "-k", "3", (char *)NULL);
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
    if (lsock < 0 || write(lsock, src.legacy ? "2" : "1", 1) != 1) return -1;
    int fd = recv_fd(lsock);
    if (fd < 0) return -1;
    *rfd = fd;
    LOGI("cam", "camgrab started: %s -s %dx%d -r %d%s", src.grab, SRC_W, SRC_H, src.rot,
         src.legacy ? " (legacy: no stills)" : src.still_w ? ", stills on request" : "");
    return 0;
}
static void grab_kill(void) { if (lsock >= 0) (void)!write(lsock, "0", 1); }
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
        uint64_t n0 = src.nframes, s0 = src.still_seq;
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
        if (w && src.nframes == n0 && src.still_seq == s0 && !src.legacy) {
            /* nothing at all: an old camgrab rejects -H/-S (usage, exit 2) -> retry without */
            LOGW("cam", "camgrab gave no frames in header mode: retrying in legacy mode (no stills)");
            src.legacy = true;
        } else LOGI("cam", "camgrab stream ended");
        close(fd);
        grab_kill();
        LOGI("cam", "camgrab stopped (%llu frames, %llu stills)", (unsigned long long)(src.nframes - n0),
             (unsigned long long)(src.still_seq - s0));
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
        if (src.want && now - cif.last_req_ns > 3000000000ull) set_want(false);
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
        grab_still();
        if (!src.legacy && src.still_w) flashled_hold_for_still(1);   /* flash photo: Nokia LED on for the still */
    }
    if (a == 0x20) cif_ctrl(val);
    if (a == 0xA4) cif_update_irq();
}
static const mmio_ops_t cif_ops = { cif_read, cif_write };

static void cam_fini(void)
{
    LOGI("cam", "ov965x: %llu reads, %llu writes; cif %llu reads, %llu writes, %llu frames; source %s, %llu frames",
         (unsigned long long)ov.nr, (unsigned long long)ov.nw, (unsigned long long)cif.nr, (unsigned long long)cif.nw,
         (unsigned long long)cif.frames, src.grab ? src.grab : "pattern", (unsigned long long)src.nframes);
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
