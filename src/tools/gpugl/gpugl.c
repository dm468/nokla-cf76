/* gpugl — GPU helper of the el71-native runner (Nokia 2780, Adreno 308): replays the GL command stream of an EL71
 * ELF (tgp_proto.h) on GLES 1.1 in an EGL pbuffer and returns the picture.  Build: port/gpu/build.sh (NDK r21e).
 * Started by the runner (dev/gpu.c) at its start, before seccomp:  gpugl SHM_FD SOCK_FD
 *   SHM_FD: memfd of TGP_SHM_SIZE (tgp_shm_hdr_t + command area + frame area), SOCK_FD: control socket.
 * Protocol on the socket: the runner writes a u32 job number; 0 = open (EGL context of hdr->w x hdr->h, info in
 * hdr->info), else run the job (hdr->len bytes of stream, hdr->flags: TGP_F_FRAME -> read back into the frame area,
 * TGP_F_CLOSE -> release EGL afterwards).  Answer: the job number, or 0xFFFFFFFF = failed.
 * Idle (no ELF using it) it holds no EGL context.  Exits when the socket closes (runner gone).
 * Version 2 (tgp2_proto.h): a GLES 2 context on the same pbuffer as well; a job starting with T2_BEGIN is replayed
 * there (OpenLara), any other job in the GLES 1.1 context (Tux Racer).  The probe answers version 2 when the GLES 2
 * context exists. */
#include <errno.h>
#include <stddef.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <poll.h>
#include <GLES/gl.h>
#include "tgp_proto.h"
#include "gpu_egl.h"
#include "gpu_replay.h"
#include "tgp2_proto.h"
#include "gpu_replay2.h"

#ifndef TGP_F_CLOSE
#define TGP_F_CLOSE 4u
#endif

static uint32_t us_since(const struct timespec *a)
{
    struct timespec b;
    clock_gettime(CLOCK_MONOTONIC, &b);
    return (uint32_t)((b.tv_sec - a->tv_sec) * 1000000 + (b.tv_nsec - a->tv_nsec) / 1000);
}

static int rd(int fd, void *p, size_t n)
{
    char *c = p;
    while (n) {
        ssize_t r = read(fd, c, n);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) return -1;
        c += r; n -= r;
    }
    return 0;
}

/* daemon mode (gpugl -d NAME [WxH]): on this phone a new EGL context hangs once the composer is stopped (the gralloc
 * service waits for vendor.display.config, hosted by the composer), so the context of the largest frame size is
 * made BEFORE KaiOS is stopped (runh.sh starts us first); the runner then connects to the abstract socket NAME and
 * passes the memfd (SCM_RIGHTS).  Smaller frames use the lower-left part of the pbuffer.  Exits when the runner's
 * connection closes, or after 120 s without one. */
static int daemon_conn(const char *name, int *shm)
{
    int ls = socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    size_t n = strlen(name);
    if (n > sizeof a.sun_path - 2) n = sizeof a.sun_path - 2;
    memcpy(a.sun_path + 1, name, n);
    if (ls < 0 || bind(ls, (struct sockaddr *)&a, offsetof(struct sockaddr_un, sun_path) + 1 + n) || listen(ls, 1)) {
        fprintf(stderr, "gpugl: socket @%s: %s\n", name, strerror(errno));
        return -1;
    }
    fprintf(stderr, "gpugl: ready on @%s\n", name);
    struct pollfd p = { ls, POLLIN, 0 };
    if (poll(&p, 1, 120000) <= 0) { fprintf(stderr, "gpugl: nobody connected\n"); return -1; }
    int c = accept(ls, NULL, NULL);
    close(ls);
    if (c < 0) return -1;
    char b;
    struct iovec iov = { &b, 1 };
    union { struct cmsghdr h; char buf[CMSG_SPACE(sizeof(int))]; } u;
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = u.buf, .msg_controllen = sizeof u.buf };
    if (recvmsg(c, &m, 0) <= 0) return -1;
    struct cmsghdr *cm = CMSG_FIRSTHDR(&m);
    if (!cm || cm->cmsg_type != SCM_RIGHTS) return -1;
    memcpy(shm, CMSG_DATA(cm), sizeof(int));
    return c;
}

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: gpugl SHM_FD SOCK_FD | gpugl -d NAME [WxH]\n"); return 2; }
    int shm = -1, sk = -1, keep = 0, pw = 320, ph = 240;
    signal(SIGPIPE, SIG_IGN);
    t2_verbose = getenv("GPUGL_VERBOSE") && *getenv("GPUGL_VERBOSE") && strcmp(getenv("GPUGL_VERBOSE"), "0");
    if (!strcmp(argv[1], "-d")) {
        if (argc > 3) sscanf(argv[3], "%dx%d", &pw, &ph);
        /* square pbuffer of the larger side: a frame fits in either orientation (OpenLara portrait 240x320) */
        if (pw < ph) pw = ph; else ph = pw;
        char info[64];
        if (!tge_init(pw, ph, info, sizeof info)) { fprintf(stderr, "gpugl: %s\n", info); return 1; }
        fprintf(stderr, "gpugl: context %dx%d made before the composer stop: %s\n", pw, ph, info);
        if (tge_has2() && tge_use(2)) {
            fprintf(stderr, "gpugl: GLES 2: %s | %s\n", (const char *)glGetString(GL_VERSION), (const char *)glGetString(GL_EXTENSIONS));
            tge_use(1);
        }
        keep = 1;
        sk = daemon_conn(argv[2], &shm);
        if (sk < 0) return 1;
    } else {
        shm = atoi(argv[1]); sk = atoi(argv[2]);
        prctl(PR_SET_PDEATHSIG, SIGKILL);
    }
    unsigned char *base = mmap(NULL, TGP_SHM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, shm, 0);
    if (base == MAP_FAILED) { fprintf(stderr, "gpugl: mmap: %s\n", strerror(errno)); return 1; }
    tgp_shm_hdr_t *hd = (tgp_shm_hdr_t *)base;
    const uint32_t *cmd = (const uint32_t *)(base + TGP_SHM_CMD);
    uint32_t *out = (uint32_t *)(base + TGP_SHM_OUT);
    int open = 0, w = 0, h = 0;
    for (;;) {
        uint32_t seq, ans;
        if (rd(sk, &seq, 4)) break;
        if (seq == 0) {
            if (keep && (hd->w > (uint32_t)pw || hd->h > (uint32_t)ph)) { hd->err = 1; ans = 0xFFFFFFFFu; goto reply; }
            if (keep) { w = hd->w; h = hd->h; tgr_init(w, h); open = 1; snprintf(hd->info, sizeof hd->info, "Adreno (kept context)"); }
            if (open && (w != (int)hd->w || h != (int)hd->h)) { tge_fini(); open = 0; }
            if (!open) {
                w = hd->w; h = hd->h;
                if (w <= 0 || h <= 0 || (uint32_t)w * h * 4 > TGP_OUT_MAX) { hd->err = 1; ans = 0xFFFFFFFFu; goto reply; }
                char info[64];
                open = tge_init(w, h, info, sizeof info);
                memcpy(hd->info, info, sizeof hd->info);
                hd->info[sizeof hd->info - 1] = 0;
                fprintf(stderr, "gpugl: open %dx%d: %s\n", w, h, info);
                if (!open) { hd->err = 2; ans = 0xFFFFFFFFu; goto reply; }
                tgr_init(w, h);
            }
            tgr_reset();
            if (tge_has2() && tge_use(2)) {
                t2_init(w, h);
                t2_reset();
                tge_use(1);
            }
            hd->err = 0;
            hd->version = tge_has2() ? TGP2_VERSION : TGP_VERSION;
            ans = 0;
        } else {
            if (!open) { ans = 0xFFFFFFFFu; goto reply; }
            struct timespec t0;
            clock_gettime(CLOCK_MONOTONIC, &t0);
            uint32_t len = hd->len, fl = hd->flags;
            if (len > TGP_CMD_MAX) len = TGP_CMD_MAX;
            int m2 = len >= 4 && TGP_OP(cmd[0]) == T2_BEGIN, got_pix = 0;
            if (m2) {
                if (!tge_use(2)) { hd->err = 4; ans = 0xFFFFFFFFu; goto reply; }
                got_pix = t2_run(cmd, len / 4, out);
                if (got_pix < 0) { hd->err = 3; got_pix = 0; }
            } else {
                tge_use(1);
                if (tgr_run(cmd, len / 4)) hd->err = 3;
            }
            if (fl & TGP_F_FRAME) {
                hd->us_replay = us_since(&t0);
                if (got_pix) ;                  /* glReadPixels result is in the frame area */
                else if (m2) t2_read(out);
                else tgr_read(out);
                hd->us_read = us_since(&t0) - hd->us_replay;
                hd->frame_seq = seq;
                hd->frames++;
                {   /* every 100 frames: replay / readback / idle (waiting for the runner) times */
                    static uint64_t sr, sd, si; static struct timespec last;
                    sr += hd->us_replay; sd += hd->us_read;
                    if (last.tv_sec) si += us_since(&last) - hd->us_replay - hd->us_read;
                    clock_gettime(CLOCK_MONOTONIC, &last);
                    if (hd->frames % 100 == 0) {
                        fprintf(stderr, "gpugl: %u frames: replay %.1f ms, readback %.1f ms, idle %.1f ms per frame, %u KB stream\n",
                                hd->frames, sr / 100e3, sd / 100e3, si / 100e3, len >> 10);
                        sr = sd = si = 0;
                    }
                }
            }
            if (fl & TGP_F_CLOSE) {
                if (tge_use(2)) t2_reset();
                tge_use(1);
                tgr_reset();
                if (!keep) tge_fini(); open = 0; fprintf(stderr, "gpugl: closed\n"); }
            hd->done = seq;
            ans = seq;
        }
    reply:
        if (write(sk, &ans, 4) != 4) break;
    }
    if (open) tge_fini();
    return 0;
}
