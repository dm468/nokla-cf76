/* dev/gpu.c — GPU rendering for EL71 ELFs on the Nokia (tuxracer port/gpu, protocol include/tgp_proto.h).
 *
 * An ELF serialises its GL calls into a command stream (its own heap) and calls the swilib entry TGP_SWI
 * (0x3F7, empty in the EL71 library).  This device points that entry of ElfPack's RAM library table at HLE slot
 * GPU_SLOT, but only when the entry is empty and the helper runs, so a real EL71 or a runner without the helper
 * leaves it empty and the ELF keeps TinyGL.
 *
 * The helper (EL71_GPU = path, default /data/local/el71n/gpugl if present; "0" = off) is an NDK binary using the
 * vendor EGL/GLES (Adreno).  It is started once here, before --seccomp is installed (the filter is inherited across
 * exec and would kill bionic code), and holds no GL context until an ELF probes.  Shared memory (memfd): header +
 * command area + frame area; control: a socketpair, u32 job numbers (tgp_proto.h, port/gpu/gpugl.c).
 *
 * Calls (HLE stub on thread F, r0 = op, r1 = tgp_req_t * in ELF memory):
 *   PROBE: open the helper's context of req->w x req->h (waits <= 5 s once), r0 = 1 ok / 0 = use TinyGL;
 *   SUBMIT: wait for the previous job (normally long done: the helper renders while the ELF builds the next frame),
 *     deliver its frame into that job's out buffer, copy the new stream into shared memory and start it.  So a
 *     frame reaches the ELF one swap later (r0 = 1 when a frame was delivered); TGP_F_SYNC waits for this one.
 *   CLOSE: the helper drops its context (GPU memory back).
 * A helper that does not answer within 2 s is considered dead: r0 = -1, the swilib entry is cleared again. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <stddef.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include "dev.h"
#include "hle.h"
#include "log.h"
#include "mem.h"
#include "timers.h"
#include "tgp_proto.h"

#define SWILIB_PTR 0xA8F6A490u          /* ElfPack: RAM library table (0 = flash A0074000) */
#define GPU_SLOT   420                  /* free (hle.tsv <= 277, hostnet 400..402, exthp 410..414, runner 496..511) */
#define DEFAULT_HELPER "/data/local/el71n/gpugl"
#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))

static unsigned char *shm;
static tgp_shm_hdr_t *hd;
static int sk = -1;
static pid_t helper_pid;
static bool dead;
static uint32_t seq, busy_seq;           /* last job sent; job in flight (0 = none) */
static uint32_t busy_out, busy_frame;    /* its frame buffer (ELF address) and TGP_F_FRAME */
static uint32_t w_, h_;
static htimer_t *poke_timer;
static uint64_t n_jobs, n_frames, n_bytes, wait_ns, n_wait;

static bool wait_answer(uint32_t want, int ms)
{
    struct pollfd p = { sk, POLLIN, 0 };
    uint64_t t0 = host_now_ns();
    for (;;) {
        int r = poll(&p, 1, ms);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) { LOGW("gpu", "helper does not answer job %u (%d ms)", want, ms); return false; }
        uint32_t a;
        ssize_t n = read(sk, &a, 4);
        if (n < 0 && errno == EINTR) continue;
        if (n != 4 || a == 0xFFFFFFFFu) { LOGW("gpu", "helper failed job %u (%zd, %08x, err %u)", want, n, a, hd->err); return false; }
        if (a == want) break;
    }
    uint64_t dt = host_now_ns() - t0;
    wait_ns += dt;
    n_wait++;
    return true;
}

static void kill_helper(const char *why)
{
    if (dead) return;
    dead = true;
    LOGW("gpu", "GPU path off: %s", why);
    uint32_t t = W(SWILIB_PTR);
    if (t && mem_writable(t + 4 * TGP_SWI, 4) && W(t + 4 * TGP_SWI) == hle_slot_addr(GPU_SLOT)) W(t + 4 * TGP_SWI) = 0xFFFFFFFFu;
    if (helper_pid > 0) kill(helper_pid, SIGKILL);
}

static bool send_job(uint32_t s) { return write(sk, &s, 4) == 4; }

/* the job in flight: wait, then hand its frame to the ELF */
static uint64_t st_out_ns;                /* copy of the frame into the ELF (per-stage statistics) */
static int finish_busy(int ms)
{
    if (!busy_seq) return 0;
    uint32_t s = busy_seq;
    busy_seq = 0;
    if (!wait_answer(s, ms)) { kill_helper("helper timeout"); return -1; }
    if (busy_frame && busy_out && hd->frame_seq == s && mem_writable(busy_out, w_ * h_ * 4)) {
        uint64_t c0 = host_now_ns();
        memcpy((void *)(uintptr_t)busy_out, shm + TGP_SHM_OUT, (size_t)w_ * h_ * 4);
        st_out_ns += host_now_ns() - c0;
        n_frames++;
        return 1;
    }
    return 0;
}

static void gpu_call(cpu_regs_t *r)
{
    uint32_t op = r->r[0], ra = r->r[1];
    r->r[0] = 0;
    if (dead || !ra || !mem_writable(ra, sizeof(tgp_req_t))) { r->r[0] = op == TGP_CALL_SUBMIT ? (uint32_t)-1 : 0; return; }
    tgp_req_t *q = (tgp_req_t *)(uintptr_t)ra;
    switch (op) {
    case TGP_CALL_PROBE: {
        finish_busy(2000);
        if (dead) return;
        if (!q->w || !q->h || q->w * q->h * 4 > TGP_OUT_MAX) return;
        hd->w = w_ = q->w;
        hd->h = h_ = q->h;
        if (!send_job(0) || !wait_answer(0, 5000)) { kill_helper("helper did not open its context"); return; }
        memcpy(q->info, hd->info, sizeof q->info);
        q->version = hd->version;
        LOGI("gpu", "ELF opened the GPU path %ux%u: %s", w_, h_, hd->info);
        r->r[0] = 1;
        return;
    }
    case TGP_CALL_SUBMIT: {
        /* per-stage statistics, logged every 100 frames: ELF time between submits, wait for the helper, copies */
        static uint64_t st_last, st_elf, st_wait, st_in, st_n, st_bytes;
        uint64_t t0 = host_now_ns();
        if (st_last) st_elf += t0 - st_last;
        int got = finish_busy(2000);
        uint64_t t1 = host_now_ns();
        st_wait += t1 - t0;
        if (got < 0) { r->r[0] = (uint32_t)-1; return; }
        uint32_t len = q->len & ~3u;
        if (len > TGP_CMD_MAX || (len && !mem_readable(q->buf, len))) {
            LOGW("gpu", "bad stream %08x len %u", q->buf, q->len);
            r->r[0] = (uint32_t)-1;
            return;
        }
        memcpy(shm + TGP_SHM_CMD, (void *)(uintptr_t)q->buf, len);
        st_in += host_now_ns() - t1;
        st_bytes += len;
        hd->len = len;
        hd->flags = q->flags & (TGP_F_FRAME | TGP_F_CLOSE);
        if (++seq == 0 || seq == 0xFFFFFFFFu) seq = 1;
        if (!send_job(seq)) { kill_helper("control socket closed"); r->r[0] = (uint32_t)-1; return; }
        n_jobs++;
        n_bytes += len;
        busy_seq = seq;
        busy_out = q->out;
        busy_frame = q->flags & TGP_F_FRAME;
        if (q->flags & TGP_F_SYNC) {
            int g = finish_busy(2000);
            if (g < 0) { r->r[0] = (uint32_t)-1; return; }
            got |= g;
        }
        q->stat[0] = hd->us_replay;
        q->stat[1] = hd->us_read;
        q->stat[2] = hd->frames;
        q->stat[3] = hd->err;
        r->r[0] = got;
        if (q->flags & TGP_F_FRAME) {
            if (++st_n == 100) {
                LOGI("gpu", "100 frames: ELF %.1f ms between submits, wait for helper %.1f ms (incl. frame copy-out %.2f ms), "
                     "stream copy-in %.2f ms, %llu KB; helper replay %.1f ms, readback %.1f ms",
                     st_elf / 1e8, st_wait / 1e8, st_out_ns / 1e8, st_in / 1e8, (unsigned long long)(st_bytes / 100 / 1024),
                     hd->us_replay / 1e3, hd->us_read / 1e3);
                st_elf = st_wait = st_in = st_out_ns = st_bytes = st_n = 0;
            }
        }
        st_last = host_now_ns();
        return;
    }
    case TGP_CALL_CLOSE:
        finish_busy(2000);
        if (dead) return;
        hd->len = 0;
        hd->flags = TGP_F_CLOSE;
        if (++seq == 0 || seq == 0xFFFFFFFFu) seq = 1;
        if (send_job(seq)) { busy_seq = seq; busy_out = 0; busy_frame = 0; finish_busy(2000); }
        LOGI("gpu", "ELF closed the GPU path: %llu jobs, %llu frames, %llu KB/job, wait %.2f ms/job",
             (unsigned long long)n_jobs, (unsigned long long)n_frames,
             (unsigned long long)(n_jobs ? n_bytes / n_jobs / 1024 : 0), n_wait ? wait_ns / 1e6 / n_wait : 0.0);
        r->r[0] = 1;
        return;
    }
}

/* ElfPack builds its RAM library ~25 s after boot (and may rebuild it): keep our entry there while it is empty */
static void poke(void *o)
{
    (void)o;
    if (dead) return;
    uint32_t t = W(SWILIB_PTR), a = t + 4 * TGP_SWI, v = hle_slot_addr(GPU_SLOT);
    if (!t || !mem_writable(a, 4)) return;
    uint32_t cur = W(a);
    if (cur == v) return;
    if (cur < 0xFFFF0000u) {
        if (log_once(0x4750550000000000ull | cur)) LOGW("gpu", "swilib %03X is used (%08x): GPU path not offered", TGP_SWI, cur);
        return;
    }
    W(a) = v;
    LOGI("gpu", "swilib %03X -> HLE slot %u (GPU path offered to ELFs)", TGP_SWI, GPU_SLOT);
}

static int gpu_init(void)
{
    const char *e = getenv("EL71_GPU");
    struct stat st;
    const char *helper = e ? e : DEFAULT_HELPER;
    if (e && (!*e || !strcmp(e, "0") || !strcmp(e, "off"))) return 0;
    if (!getenv("EL71_GPU_SOCK") && stat(helper, &st)) return 0;
    int fd = (int)syscall(SYS_memfd_create, "el71n-gpu", 0);
    if (fd < 0) { LOGW("gpu", "memfd_create: %s: GPU path off", strerror(errno)); return 0; }
    if (ftruncate(fd, TGP_SHM_SIZE)) { LOGW("gpu", "ftruncate: %s", strerror(errno)); close(fd); return 0; }
    shm = mmap(NULL, TGP_SHM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (shm == MAP_FAILED) { shm = NULL; LOGW("gpu", "mmap: %s", strerror(errno)); close(fd); return 0; }
    hd = (tgp_shm_hdr_t *)shm;
    hd->magic = TGP_SHM_MAGIC;
    /* EL71_GPU_SOCK=NAME: the helper already runs (started by runh.sh before KaiOS stopped: on this phone a new EGL
     * context hangs once the composer is gone); connect to its abstract socket and pass the memfd */
    const char *sn = getenv("EL71_GPU_SOCK");
    if (sn && *sn) {
        int c = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        struct sockaddr_un a = { .sun_family = AF_UNIX };
        size_t n = strlen(sn);
        if (n > sizeof a.sun_path - 2) n = sizeof a.sun_path - 2;
        memcpy(a.sun_path + 1, sn, n);
        if (c < 0 || connect(c, (struct sockaddr *)&a, offsetof(struct sockaddr_un, sun_path) + 1 + n)) {
            LOGW("gpu", "no GPU helper on @%s: %s", sn, strerror(errno));
            if (c >= 0) close(c);
            return 0;
        }
        char b = 'M';
        struct iovec iov = { &b, 1 };
        union { struct cmsghdr h; char buf[CMSG_SPACE(sizeof(int))]; } u;
        memset(&u, 0, sizeof u);
        struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = u.buf, .msg_controllen = sizeof u.buf };
        struct cmsghdr *cm = CMSG_FIRSTHDR(&m);
        cm->cmsg_level = SOL_SOCKET; cm->cmsg_type = SCM_RIGHTS; cm->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(cm), &fd, sizeof fd);
        if (sendmsg(c, &m, 0) != 1) { LOGW("gpu", "sendmsg: %s", strerror(errno)); close(c); return 0; }
        close(fd);
        sk = c;
        hle_bind_fn(GPU_SLOT, (void *)gpu_call, 0, "gpu_gl");
        poke_timer = htimer_new("gpu", poke, NULL);
        htimer_periodic_at(poke_timer, host_now_ns() + 1000000000ull, 2000000000ull);
        LOGI("gpu", "GPU helper on @%s (shm %u KB)", sn, TGP_SHM_SIZE >> 10);
        return 0;
    }
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sv)) { LOGW("gpu", "socketpair: %s", strerror(errno)); return 0; }
    pid_t pid = fork();
    if (pid < 0) { LOGW("gpu", "fork: %s", strerror(errno)); return 0; }
    if (pid == 0) {
        sigset_t all; sigemptyset(&all); sigprocmask(SIG_SETMASK, &all, NULL);
        struct sigaction sa = { .sa_handler = SIG_DFL };
        for (int i = 1; i < 32; i++) if (i != SIGKILL && i != SIGSTOP) sigaction(i, &sa, NULL);
        prctl(PR_SET_PDEATHSIG, SIGKILL);
        int a = dup2(fd, 3), b = dup2(sv[1], 4);
        for (int i = 5; i < 1024; i++) close(i);
        if (a != 3 || b != 4) _exit(126);
        /* helper's stderr: EL71_GPU_LOG or gpugl.log next to the helper */
        char lp[512];
        const char *le = getenv("EL71_GPU_LOG"), *sl = strrchr(helper, '/');
        if (le) snprintf(lp, sizeof lp, "%s", le);
        else snprintf(lp, sizeof lp, "%.*sgpugl.log", sl ? (int)(sl - helper + 1) : 0, helper);
        int lf = open(lp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (lf >= 0) { dup2(lf, 2); close(lf); }
        execl(helper, helper, "3", "4", (char *)NULL);
        _exit(127);
    }
    close(sv[1]);
    close(fd);
    sk = sv[0];
    helper_pid = pid;
    hle_bind_fn(GPU_SLOT, (void *)gpu_call, 0, "gpu_gl");
    poke_timer = htimer_new("gpu", poke, NULL);
    htimer_periodic_at(poke_timer, host_now_ns() + 1000000000ull, 2000000000ull);
    LOGI("gpu", "GPU helper %s pid %d (shm %u KB)", helper, pid, TGP_SHM_SIZE >> 10);
    return 0;
}

static void gpu_fini(void)
{
    if (helper_pid > 0) {
        LOGI("gpu", "GPU: %llu jobs, %llu frames delivered, avg stream %llu KB, avg wait %.2f ms", (unsigned long long)n_jobs,
             (unsigned long long)n_frames, (unsigned long long)(n_jobs ? n_bytes / n_jobs / 1024 : 0),
             n_wait ? wait_ns / 1e6 / n_wait : 0.0);
        if (sk >= 0) close(sk);
        kill(helper_pid, SIGKILL);
    }
}

EL71_DEVICE(gpu, .init = gpu_init, .fini = gpu_fini, .prio = 111);
