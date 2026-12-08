/* fbspeed.c — fb0 throughput probe for the Nokia 2780 SPI panel (KaiOS stopped, nobody else on fb0).
 * build: arm-linux-gnueabihf-gcc -O2 -static -marm -march=armv7-a+fp -I../../runner/include -o fbspeed fbspeed.c
 * fbspeed MODE FRAMES [HZ [single]]   |   fbspeed te   |   fbspeed dump FILE (fb0 read-back via mmap: read() of fb0
 * returns 0 bytes on this kernel)
 *   MODE pan    : draw into fb0 mmap + FBIOPAN_DISPLAY (what fb.c did up to 2026-12-08)
 *        commit : draw into a cached ION buffer + MSMFB_ATOMIC_COMMIT (what the KaiOS hwcomposer does)
 *        uncached: same with an uncached ION buffer
 *   HZ 0 = as fast as possible.  Picture: moving vertical white bar + horizontal colour bands (tearing shows as a
 *   broken bar).  Prints per-call time, frames/s, SPI transfers/bytes counted by the kernel, CPU time. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <poll.h>
#include <dirent.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <linux/fb.h>
#include "msmfb.h"

_Static_assert(sizeof(struct mdp_input_layer32) == 180, "mdp_input_layer layout");

static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }
static long long stat_ll(const char *n)
{
    char p[128], b[64] = { 0 };
    snprintf(p, sizeof p, "/sys/bus/spi/devices/spi3.0/statistics/%s", n);
    int fd = open(p, O_RDONLY);
    if (fd < 0) return -1;
    ssize_t r = read(fd, b, sizeof b - 1);
    close(fd);
    return r > 0 ? atoll(b) : -1;
}
static int nfds(void)
{
    DIR *d = opendir("/proc/self/fd");
    int n = 0;
    if (!d) return -1;
    while (readdir(d)) n++;
    closedir(d);
    return n;
}
static long long te_count(void)     /* /proc/interrupts line TE_GPIO, all CPUs */
{
    FILE *f = fopen("/proc/interrupts", "r");
    char l[512];
    long long n = -1;
    while (f && fgets(l, sizeof l, f))
        if (strstr(l, "TE_GPIO")) {
            n = 0;
            char *p = strchr(l, ':') + 1, *e;
            for (int i = 0; i < 4; i++) { n += strtoll(p, &e, 10); p = e; }
        }
    if (f) fclose(f);
    return n;
}
static void draw(uint8_t *m, unsigned line, int f)
{
    int bx = (f * 6) % 240;
    for (int y = 0; y < 320; y++) {
        uint16_t *o = (uint16_t *)(m + (size_t)y * line);
        uint16_t c = (uint16_t)((((y + f) / 20) & 1) ? 0x001F : (((y / 20) % 3) == 0 ? 0xF800 : 0x07E0));
        for (int x = 0; x < 240; x++) o[x] = (x >= bx && x < bx + 12) ? 0xFFFF : c;
    }
}

int main(int argc, char **argv)
{
    const char *mode = argc > 1 ? argv[1] : "pan";
    if (!strcmp(mode, "dump")) {        /* fbspeed dump FILE [DEV]: fb0 memory (mmap, 320 lines x stride) -> FILE */
        /* DEV other than fb0 (e.g. /dev/graphics/fb1, held open by the runner: no power change on our open/close):
         * all yres_virtual lines; prints "yoffset N line L" = the buffer that was panned last */
        const char *dev = argc > 3 ? argv[3] : "/dev/graphics/fb0";
        int f = open(dev, O_RDWR | O_CLOEXEC);
        struct fb_fix_screeninfo fx;
        struct fb_var_screeninfo vx;
        if (f < 0 || ioctl(f, FBIOGET_FSCREENINFO, &fx) || ioctl(f, FBIOGET_VSCREENINFO, &vx)) { perror(dev); return 1; }
        uint8_t *m = mmap(NULL, fx.smem_len, PROT_READ, MAP_SHARED, f, 0);
        if (m == MAP_FAILED) { perror("mmap"); return 1; }
        unsigned lines = argc > 3 ? vx.yres_virtual : 320;
        if ((size_t)lines * fx.line_length > fx.smem_len) lines = fx.smem_len / fx.line_length;
        FILE *o = fopen(argc > 2 ? argv[2] : "fb0.raw", "wb");
        if (!o || fwrite(m, fx.line_length, lines, o) != lines) { perror("write"); return 1; }
        fclose(o);
        if (argc > 3) printf("yoffset %u line %u lines %u\n", vx.yoffset, fx.line_length, lines);
        return 0;
    }
    int frames = argc > 2 ? atoi(argv[2]) : 100, hz = argc > 3 ? atoi(argv[3]) : 0;
    int fd = open("/dev/graphics/fb0", O_RDWR | O_CLOEXEC);
    if (fd < 0) { perror("fb0"); return 1; }
    struct fb_var_screeninfo var;
    struct fb_fix_screeninfo fix;
    if (ioctl(fd, FBIOGET_VSCREENINFO, &var) || ioctl(fd, FBIOGET_FSCREENINFO, &fix)) { perror("screeninfo"); return 1; }
    unsigned line = fix.line_length;
    size_t len = (size_t)line * 320;
    printf("fb0 %ux%u line %u smem %u, mode %s, %d frames, hz %d\n", var.xres, var.yres, line, fix.smem_len, mode,
           frames, hz);
    uint8_t *fbm = mmap(NULL, fix.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (fbm == MAP_FAILED) { perror("mmap fb0"); return 1; }
    int commit = strcmp(mode, "pan") != 0, ionfd = -1, buffd = -1, fd0 = nfds();
    uint8_t *buf = fbm;
    struct msm_ion_alloc ia = { (uint32_t)((len + 4095) & ~4095u), 4096, 1u << MSM_ION_SYSTEM_HEAP,
                                strcmp(mode, "uncached") ? MSM_ION_FLAG_CACHED : 0, 0 };
    if (commit) {
        ionfd = open("/dev/ion", O_RDONLY | O_CLOEXEC);
        if (ionfd < 0 || ioctl(ionfd, MSM_ION_IOC_ALLOC, &ia)) { perror("ion alloc"); return 1; }
        struct msm_ion_fd sh = { ia.handle, -1 };
        if (ioctl(ionfd, MSM_ION_IOC_SHARE, &sh)) { perror("ion share"); return 1; }
        buffd = sh.fd;
        buf = mmap(NULL, ia.len, PROT_READ | PROT_WRITE, MAP_SHARED, buffd, 0);
        if (buf == MAP_FAILED) { perror("mmap ion"); return 1; }
        printf("ion: %u bytes, flags %u, dma-buf fd %d\n", ia.len, ia.flags, buffd);
    }
    struct mdp_input_layer32 L;
    memset(&L, 0, sizeof L);
    L.alpha = 0xFF;
    L.blend_op = 1;                     /* BLEND_OP_OPAQUE */
    L.src_rect = (struct mdp_rect32){ 0, 0, 240, 320 };
    L.dst_rect = (struct mdp_rect32){ 0, 0, 240, 320 };
    L.buffer.width = line / 2;
    L.buffer.height = 320;
    L.buffer.format = MDP_RGB_565;
    L.buffer.planes[0] = (struct mdp_layer_plane32){ buffd, 0, line };
    L.buffer.plane_count = 1;
    L.buffer.fence = -1;

    if (!strcmp(mode, "te")) {          /* panel TE rate: TE_GPIO interrupts while vsync is enabled */
        int one = 1, zero = 0;
        if (ioctl(fd, _IOW('m', 160, unsigned int), &one)) perror("vsync ctrl");
        usleep(200000);
        long long c0 = te_count();
        double ta = now();
        sleep(2);
        long long c1 = te_count();
        double tb = now();
        ioctl(fd, _IOW('m', 160, unsigned int), &zero);
        printf("te: %lld interrupts in %.3f s = %.2f Hz\n", c1 - c0, tb - ta, (c1 - c0) / (tb - ta));
        return 0;
    }
    int single = argc > 4 && !strcmp(argv[4], "single");   /* commit, wait for its own release fence, pause */
    double s_min = 1e9, s_max = 0, s_sum = 0;
    int s_n = 0;
    long long a0 = stat_ll("spi_async"), s0 = stat_ll("spi_sync"), b0 = stat_ll("bytes_tx");
    struct rusage r0, r1;
    getrusage(RUSAGE_SELF, &r0);
    double t0 = now(), call_sum = 0, call_max = 0, draw_sum = 0, rel_wait = 0;
    int hist[40] = { 0 };
    if (getenv("FIFO")) {
        struct sched_param sp = { .sched_priority = atoi(getenv("FIFO")) };
        if (sched_setscheduler(0, SCHED_FIFO, &sp)) perror("SCHED_FIFO");
    }
    int errs = 0, last_rel = -1, rel_ok = 0;
    for (int f = 0; f < frames; f++) {
        if (hz > 0) {
            double due = t0 + (double)f / hz, n = now();
            if (due > n) usleep((useconds_t)((due - n) * 1e6));
        }
        double td = now();
        draw(buf, line, f);
        double tc = now();
        draw_sum += tc - td;
        int r;
        if (!commit) {
            var.xoffset = var.yoffset = 0;
            var.activate = FB_ACTIVATE_VBL;
            r = ioctl(fd, FBIOPAN_DISPLAY, &var);
        } else {
            struct mdp_layer_commit32 c;
            memset(&c, 0, sizeof c);
            c.version = MDP_COMMIT_VERSION_1_0;
            c.release_fence = c.retire_fence = -1;
            c.input_layers = (uint32_t)(uintptr_t)&L;
            c.input_layer_cnt = 1;
            r = ioctl(fd, MSMFB_ATOMIC_COMMIT, &c);
            if (!r && single) {
                struct pollfd p = { c.release_fence, POLLIN, 0 };
                double tw = now();
                if (poll(&p, 1, 500) == 1) {
                    double w = now() - tw;
                    s_sum += w; s_n++;
                    if (w < s_min) s_min = w;
                    if (w > s_max) s_max = w;
                }
                usleep(30000 + (f * 7919) % 40000);
            }
            if (!r) {
                if (c.retire_fence >= 0) close(c.retire_fence);
                if (last_rel >= 0) close(last_rel);
                last_rel = c.release_fence;
            }
        }
        double dt = now() - tc;
        int b = (int)(dt * 1e3 / 5);
        hist[b < 39 ? b : 39]++;
        call_sum += dt;
        if (dt > call_max) call_max = dt;
        if (r && errs++ < 5) printf("frame %d: ioctl: %s\n", f, strerror(errno));
    }
    double t_end = now();
    if (last_rel >= 0) {                /* the last frame: release fence = transfer done? */
        struct pollfd p = { last_rel, POLLIN, 0 };
        double tw = now();
        rel_ok = poll(&p, 1, 500);
        rel_wait = now() - tw;
        close(last_rel);
    }
    getrusage(RUSAGE_SELF, &r1);
    long long a1 = stat_ll("spi_async"), s1 = stat_ll("spi_sync"), b1 = stat_ll("bytes_tx");
    double el = t_end - t0;
    double cpu = (r1.ru_utime.tv_sec - r0.ru_utime.tv_sec) + (r1.ru_utime.tv_usec - r0.ru_utime.tv_usec) / 1e6 +
                 (r1.ru_stime.tv_sec - r0.ru_stime.tv_sec) + (r1.ru_stime.tv_usec - r0.ru_stime.tv_usec) / 1e6;
    printf("%s: %d frames in %.3f s = %.1f fps; ioctl avg %.1f ms max %.1f ms; draw avg %.2f ms; errors %d\n", mode,
           frames, el, frames / el, call_sum / frames * 1e3, call_max * 1e3, draw_sum / frames * 1e3, errs);
    printf("spi: async +%lld sync +%lld bytes_tx +%lld (%.0f per frame); cpu %.2f s (%.0f%% of wall)\n", a1 - a0,
           s1 - s0, b1 - b0, (double)(b1 - b0) / frames, cpu, cpu / el * 100);
    printf("ioctl time histogram (5 ms bins):");
    for (int i = 0; i < 40; i++) if (hist[i]) printf(" %d-%d:%d", i * 5, i * 5 + 5, hist[i]);
    printf("\n");
    if (single) printf("single: own release fence after ioctl: n %d min %.1f avg %.1f max %.1f ms\n", s_n,
                       s_min * 1e3, s_n ? s_sum / s_n * 1e3 : 0, s_max * 1e3);
    if (commit) printf("last release fence: poll=%d after %.1f ms; fds before %d after %d\n", rel_ok, rel_wait * 1e3,
                       fd0, nfds());
    return 0;
}
