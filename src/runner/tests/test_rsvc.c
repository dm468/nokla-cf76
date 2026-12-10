/* tests/test_rsvc.c — dev/rsvc*.c, the runner services swilib entry (include/rsvc_proto.h): entry offered only while
 * empty, probe, clock, direct present (formats, rotation, the firmware taking the screen back), fast files (sandbox,
 * limits), sockets (loopback server + fake DNS server, refused destinations), compute (vectors from python
 * cryptography / zlib, async jobs), bad pointers everywhere.  `make test TESTS=rsvc` */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "test.h"
#include "hle.h"
#include "display.h"
#include "rsvc.h"
#include "rsvc_vectors.h"

#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define SWILIB_PTR 0xA8F6A490u
#define TAB   0xA8F78000u               /* fake ElfPack library table */
#define REQ   0xA8C00000u               /* small structs */
#define STR   0xA8C01000u               /* strings */
#define BUF   0xA8C10000u               /* 512 KB */
#define BUF2  0xA8C90000u               /* 512 KB */
#define P(a) ((void *)(uintptr_t)(a))

static int32_t call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = op, r.r[1] = a1, r.r[2] = a2, r.r[3] = a3;
    rsvc_call(&r);
    return (int32_t)r.r[0];
}

/* usleep() returns early here (the runner's timer signals): sleep by the clock */
static void sleep_us(uint64_t us)
{
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    do { usleep(1000); clock_gettime(CLOCK_MONOTONIC, &t); }
    while ((uint64_t)((t.tv_sec - t0.tv_sec) * 1000000ll + (t.tv_nsec - t0.tv_nsec) / 1000) < us);
}

static uint32_t gstr(uint32_t at, const char *s) { strcpy(P(at), s); return at; }

TEST(rsvc_entry_probe_clock)
{
    uint32_t saved = W(SWILIB_PTR);
    W(SWILIB_PTR) = TAB;
    W(TAB + 4 * RSVC_SWI) = 0xFFFFFFFFu;
    rsvc_poke();
    uint32_t e = W(TAB + 4 * RSVC_SWI);
    CHECK(e - RSVC_SLOT_LO < RSVC_SLOT_HI - RSVC_SLOT_LO);
    CHECK(hle_slot_of_addr(e) >= 0);
    W(TAB + 4 * RSVC_SWI) = 0xA0123457u;            /* a real function there: left alone */
    rsvc_poke();
    CHECK_EQ(W(TAB + 4 * RSVC_SWI), 0xA0123457u);
    W(SWILIB_PTR) = saved;

    rsvc_info_t *inf = P(REQ);
    memset(inf, 0x55, sizeof *inf + 16);
    inf->size = sizeof *inf;
    CHECK_EQ(call(RSVC_PROBE, REQ, 0, 0), RSVC_VERSION);
    CHECK_EQ(inf->version, RSVC_VERSION);
    CHECK(inf->features & RSVC_F_CLOCK);
    CHECK(inf->features & RSVC_F_PRESENT);
    CHECK(inf->features & RSVC_F_CPU);
    CHECK_EQ(inf->max_files, 16);
    CHECK_EQ(*(uint32_t *)P(REQ + sizeof *inf), 0x55555555u);      /* nothing written past size */
    inf->size = 8;                                                   /* an older, smaller struct */
    CHECK_EQ(call(RSVC_PROBE, REQ, 0, 0), RSVC_VERSION);
    CHECK_EQ(call(RSVC_PROBE, 0, 0, 0), RSVC_VERSION);
    CHECK_EQ(call(RSVC_PROBE, 0x00001000u, 0, 0), -RSVC_EFAULT);
    CHECK_EQ(call(RSVC_PROBE, 0x0F000000u, 0, 0), -RSVC_EFAULT);   /* HLE slot page: not ELF memory */
    CHECK_EQ(call(0x7FFu, 0, 0, 0), -RSVC_ENOSYS);
    CHECK_EQ(call(0xA8123456u, 2, 0, 0), -RSVC_ENOSYS);             /* IsAnyOfAccessoriesConnected(ptr, n) style call */

    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[0] = RSVC_CLOCK_MONO_US;
    rsvc_call(&r);
    uint64_t a = r.r[0] | (uint64_t)r.r[1] << 32;
    sleep_us(20000);
    memset(&r, 0, sizeof r);
    r.r[0] = RSVC_CLOCK_MONO_US;
    rsvc_call(&r);
    uint64_t b = r.r[0] | (uint64_t)r.r[1] << 32;
    CHECK(b - a >= 19000 && b - a < 2000000);
    if (!(b - a >= 19000 && b - a < 2000000)) printf("  a=%llu b=%llu\n", (unsigned long long)a, (unsigned long long)b);
    uint32_t ms = (uint32_t)call(RSVC_CLOCK_MONO_MS, 0, 0, 0);
    CHECK((uint32_t)(b / 1000) - ms < 1000u || ms - (uint32_t)(b / 1000) < 1000u);
    rsvc_time_t *t = P(REQ);
    CHECK_EQ(call(RSVC_CLOCK_REAL, REQ, 0, 0), 0);
    int64_t now = time(NULL), sec = (int64_t)((uint64_t)t->sec_hi << 32 | t->sec_lo);
    CHECK(sec - now <= 1 && now - sec <= 1);
    CHECK(t->usec < 1000000);
    CHECK_EQ(call(RSVC_CLOCK_REAL, 0xA0000000u, 0, 0), -RSVC_EFAULT);   /* flash: readable, not writable */
}

TEST(rsvc_present)
{
    display_t *d = display_get();
    uint16_t *f16 = P(BUF);
    uint32_t *f32 = P(BUF);
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565), -RSVC_EPERM);   /* not acquired */
    CHECK_EQ(call(RSVC_PRESENT_ACQUIRE, 0, 0, 0), 0);
    CHECK_EQ(call(RSVC_PRESENT_STATUS, 0, 0, 0), 1);
    for (int i = 0; i < 240 * 320; i++) f16[i] = (uint16_t)(i * 7);
    uint32_t frames0 = d->frames;
    int32_t n1 = call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565);
    CHECK(n1 > 0);
    CHECK_EQ(d->frames, frames0 + 1);
    CHECK(!memcmp(d->pix, f16, 240 * 320 * 2));
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565), n1 + 1);
    /* 320x240 XRGB8888, frame top on the right edge: screen (x, y) = frame (y, 239 - x) */
    for (int y = 0; y < 240; y++)
        for (int x = 0; x < 320; x++) f32[y * 320 + x] = (uint32_t)(x << 12 | y);   /* r/g/b from x, y */
    CHECK(call(RSVC_PRESENT_FRAME, BUF, 320 | 240 << 16, RSVC_PF_XRGB8888 | RSVC_PF_ROT90) > 0);
    int bad = 0;
    for (int y = 0; y < 320; y++)
        for (int x = 0; x < 240; x++) {
            uint32_t v = f32[(239 - x) * 320 + y];
            uint16_t want = (uint16_t)(((v >> 8) & 0xF800) | ((v >> 5) & 0x07E0) | ((v >> 3) & 0x1F));
            if (d->pix[y * d->stride + x] != want) bad++;
        }
    CHECK_EQ(bad, 0);
    for (int i = 0; i < 320 * 240; i++) f16[i] = (uint16_t)(i * 13 + 5);
    CHECK(call(RSVC_PRESENT_FRAME, BUF, 320 | 240 << 16, RSVC_PF_RGB565 | RSVC_PF_ROT270) > 0);
    bad = 0;
    for (int y = 0; y < 320; y++)
        for (int x = 0; x < 240; x++) if (d->pix[y * d->stride + x] != f16[x * 320 + 319 - y]) bad++;
    CHECK_EQ(bad, 0);
    /* refused: wrong sizes / formats / pointers */
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 320 | 240 << 16, RSVC_PF_RGB565), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565 | RSVC_PF_ROT90), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, 7), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, 0x30), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_PRESENT_FRAME, 0xA8FF0000u, 240 | 320 << 16, RSVC_PF_RGB565), -RSVC_EFAULT);   /* runs off SDRAM */
    CHECK_EQ(call(RSVC_PRESENT_FRAME, 0x10000000u, 240 | 320 << 16, RSVC_PF_RGB565), -RSVC_EFAULT);   /* runner text */
    /* the firmware draws: within the grace (the ELF's last LCD-layer frame) nothing happens, later it takes over */
    CHECK_EQ(call(RSVC_PRESENT_ACQUIRE, 0, 0, 0), 0);
    display_mark_dirty(0, 0, 10, 10);
    display_frame_done();
    CHECK_EQ(call(RSVC_PRESENT_STATUS, 0, 0, 0), 1);
    sleep_us(320000);
    display_mark_dirty(0, 0, 240, 40);
    display_frame_done();
    CHECK_EQ(call(RSVC_PRESENT_STATUS, 0, 0, 0), -RSVC_EPIPE);
    for (int i = 0; i < 240 * 320; i++) f16[i] = 0x1234;
    uint16_t keep = d->pix[5];
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565), -RSVC_EPIPE);
    CHECK_EQ(d->pix[5], keep);                                       /* the firmware's picture stays */
    CHECK_EQ(call(RSVC_PRESENT_ACQUIRE, 0, 0, 0), 0);               /* the ELF's next onfocus */
    CHECK(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565) > 0);
    CHECK_EQ(d->pix[5], 0x1234);
    /* firmware pixels pending (not yet flushed) at the next present: refused, the firmware's pixels stay */
    sleep_us(320000);
    d->pix[7] = 0x0BAD;
    display_mark_dirty(7, 0, 8, 1);
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565), -RSVC_EPIPE);
    CHECK_EQ(d->pix[7], 0x0BAD);
    display_frame_done();                                            /* the firmware's own flush */
    CHECK_EQ(call(RSVC_PRESENT_ACQUIRE, 0, 0, 0), 0);
    CHECK_EQ(call(RSVC_PRESENT_RELEASE, 0, 0, 0), 0);
    CHECK_EQ(call(RSVC_PRESENT_STATUS, 0, 0, 0), 0);
    CHECK_EQ(call(RSVC_PRESENT_FRAME, BUF, 240 | 320 << 16, RSVC_PF_RGB565), -RSVC_EPERM);
    /* cost of one frame on this host (qemu on the PC: only a rough number) */
    CHECK_EQ(call(RSVC_PRESENT_ACQUIRE, 0, 0, 0), 0);
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < 50; i++) call(RSVC_PRESENT_FRAME, BUF, 320 | 240 << 16, RSVC_PF_XRGB8888 | RSVC_PF_ROT90);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    printf("  present 320x240 XRGB8888 rot90: %.2f ms/frame (this host)\n",
           ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / 1e6 / 50);
    call(RSVC_PRESENT_RELEASE, 0, 0, 0);
}

TEST(rsvc_files)
{
    const char *root = "build/rsvc-test-elfdata";
    if (system("rm -rf build/rsvc-test-elfdata build/rsvc-test-outside && mkdir -p build/rsvc-test-outside && echo secret > build/rsvc-test-outside/s")) printf("  setup failed\n");
    setenv("EL71_ELFDATA", root, 1);
    int32_t fd = call(RSVC_FILE_OPEN, gstr(STR, "a.txt"), RSVC_O_RDWR | RSVC_O_CREAT | RSVC_O_TRUNC, 0);
    CHECK(fd >= 0);
    struct stat st;
    CHECK_EQ(stat(root, &st), 0);
    CHECK_EQ(st.st_mode & 0777, 0700);
    memcpy(P(BUF), "hello runner files", 18);
    CHECK_EQ(call(RSVC_FILE_WRITE, fd, BUF, 18), 18);
    CHECK_EQ(call(RSVC_FILE_SEEK, fd, 6, RSVC_SEEK_SET), 6);
    memset(P(BUF2), 0, 64);
    CHECK_EQ(call(RSVC_FILE_READ, fd, BUF2, 64), 12);
    CHECK(!memcmp(P(BUF2), "runner files", 12));
    CHECK_EQ(call(RSVC_FILE_READ, fd, BUF2, 64), 0);
    CHECK_EQ(call(RSVC_FILE_SEEK, fd, -5, RSVC_SEEK_END), 13);
    CHECK_EQ(call(RSVC_FILE_SEEK, fd, -50, RSVC_SEEK_CUR), -RSVC_EINVAL);
    rsvc_stat_t *s = P(REQ);
    CHECK_EQ(call(RSVC_FILE_FSTAT, fd, REQ, 0), 0);
    CHECK_EQ(s->size_lo, 18);
    CHECK_EQ(s->is_dir, 0);
    CHECK_EQ(call(RSVC_FILE_READ, fd, 0xA0000000u, 4), -RSVC_EFAULT);     /* read INTO flash */
    CHECK_EQ(call(RSVC_FILE_READ, fd, 0x0F000000u, 4), -RSVC_EFAULT);
    CHECK_EQ(call(RSVC_FILE_WRITE, fd, 0x10000000u, 4), -RSVC_EFAULT);    /* runner memory out */
    CHECK_EQ(call(RSVC_FILE_CLOSE, fd, 0, 0), 0);
    CHECK_EQ(call(RSVC_FILE_CLOSE, fd, 0, 0), -RSVC_EBADF);
    CHECK_EQ(call(RSVC_FILE_READ, fd, BUF2, 4), -RSVC_EBADF);
    CHECK_EQ(call(RSVC_FILE_READ, 1000, BUF2, 4), -RSVC_EBADF);
    /* folders, backslashes, stat, readdir, unlink */
    CHECK_EQ(call(RSVC_FILE_MKDIR, gstr(STR, "Saves"), 0, 0), 0);
    CHECK_EQ(call(RSVC_FILE_MKDIR, gstr(STR, "Saves"), 0, 0), -RSVC_EEXIST);
    fd = call(RSVC_FILE_OPEN, gstr(STR, "Saves\\slot1.sav"), RSVC_O_WRONLY | RSVC_O_CREAT | RSVC_O_EXCL, 0);
    CHECK(fd >= 0);
    CHECK_EQ(call(RSVC_FILE_WRITE, fd, BUF, 5), 5);
    call(RSVC_FILE_CLOSE, fd, 0, 0);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "Saves/slot1.sav"), RSVC_O_WRONLY | RSVC_O_CREAT | RSVC_O_EXCL, 0), -RSVC_EEXIST);
    CHECK_EQ(call(RSVC_FILE_STAT, gstr(STR, "Saves/slot1.sav"), REQ, 0), 0);
    CHECK_EQ(s->size_lo, 5);
    CHECK_EQ(call(RSVC_FILE_STAT, gstr(STR, "Saves"), REQ, 0), 0);
    CHECK_EQ(s->is_dir, 1);
    CHECK_EQ(call(RSVC_FILE_STAT, gstr(STR, ""), REQ, 0), 0);
    CHECK_EQ(s->is_dir, 1);
    CHECK_EQ(call(RSVC_FILE_STAT, gstr(STR, "nope"), REQ, 0), -RSVC_ENOENT);
    rsvc_dirent_t *de = P(REQ);
    int seen = 0;
    for (uint32_t i = 0; i < 10; i++) {
        int32_t rc = call(RSVC_FILE_READDIR, gstr(STR, ""), i, REQ);
        if (rc == -RSVC_ENOENT) break;
        CHECK_EQ(rc, 0);
        if (!strcmp(de->name, "a.txt")) seen |= 1;
        if (!strcmp(de->name, "Saves") && de->st.is_dir) seen |= 2;
    }
    CHECK_EQ(seen, 3);
    CHECK_EQ(call(RSVC_FILE_UNLINK, gstr(STR, "Saves"), 0, 0), -RSVC_ENOTEMPTY);
    CHECK_EQ(call(RSVC_FILE_UNLINK, gstr(STR, "Saves/slot1.sav"), 0, 0), 0);
    CHECK_EQ(call(RSVC_FILE_UNLINK, gstr(STR, "Saves"), 0, 0), 0);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "Saves"), 0, 0), -RSVC_ENOENT);
    /* sandbox: no way out of the root */
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "../rsvc-test-outside/s"), 0, 0), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "a/../../x"), 0, 0), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "/etc/passwd"), 0, 0), -RSVC_ENOENT);     /* = <root>/etc/passwd */
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "4:\\x"), 0, 0), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, ""), 0, 0), -RSVC_EISDIR);
    CHECK_EQ(symlink("../rsvc-test-outside", "build/rsvc-test-elfdata/lnk"), 0);
    CHECK_EQ(symlink("../rsvc-test-outside/s", "build/rsvc-test-elfdata/flnk"), 0);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "lnk/s"), 0, 0), -RSVC_ENOTDIR);
    CHECK(call(RSVC_FILE_OPEN, gstr(STR, "flnk"), 0, 0) < 0);
    CHECK_EQ(call(RSVC_FILE_STAT, gstr(STR, "flnk"), REQ, 0), -RSVC_ENOENT);
    mkfifo("build/rsvc-test-elfdata/fifo", 0600);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "fifo"), 0, 0), -RSVC_EACCES);   /* no hang, refused */
    CHECK_EQ(call(RSVC_FILE_OPEN, 0x00002000u, 0, 0), -RSVC_EFAULT);
    CHECK_EQ(call(RSVC_FILE_OPEN, gstr(STR, "a.txt"), 0x12345, 0), -RSVC_EINVAL);
    memset(P(STR), 'x', 300);
    *(char *)P(STR + 300) = 0;
    CHECK_EQ(call(RSVC_FILE_OPEN, STR, 0, 0), -RSVC_ENAMETOOLONG);
    /* limit: 16 open files */
    int32_t fds[17];
    int got = 0;
    for (int i = 0; i < 17; i++) { fds[i] = call(RSVC_FILE_OPEN, gstr(STR, "a.txt"), 0, 0); if (fds[i] >= 0) got++; }
    CHECK_EQ(got, 16);
    CHECK_EQ(fds[16], -RSVC_EMFILE);
    for (int i = 0; i < 16; i++) call(RSVC_FILE_CLOSE, fds[i], 0, 0);
    unsetenv("EL71_ELFDATA");
}

/* ---- net: a loopback TCP echo server and a fake DNS server ---- */
static int srv_tcp, srv_udp;
static void *srv_thread(void *a)
{
    (void)a;
    int c = accept(srv_tcp, NULL, NULL);
    char b[256];
    ssize_t n = recv(c, b, sizeof b, 0);
    if (n > 0) { b[0] = 'E'; send(c, b, n, 0); }
    close(c);
    /* DNS: answer one A query for "test.example" with 10.1.2.3 (after a CNAME), NXDOMAIN for anything else */
    uint8_t m[512];
    struct sockaddr_in from;
    socklen_t fl = sizeof from;
    for (int k = 0; k < 2; k++) {
        n = recvfrom(srv_udp, m, sizeof m, 0, (struct sockaddr *)&from, &fl);
        if (n < 12) continue;
        bool ok = memmem(m, n, "\4test\7example", 13) != NULL;
        m[2] = 0x81; m[3] = ok ? 0x80 : 0x83;
        m[6] = 0; m[7] = ok ? 2 : 0;
        unsigned len = (unsigned)n;
        if (ok) {
            static const uint8_t ans[] = { 0xC0, 12, 0, 5, 0, 1, 0, 0, 0, 60, 0, 4, 1, 'x', 0xC0, 12,
                                           0xC0, 12, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, 10, 1, 2, 3 };
            memcpy(m + len, ans, sizeof ans);
            len += sizeof ans;
        }
        sendto(srv_udp, m, len, 0, (struct sockaddr *)&from, fl);
    }
    return NULL;
}

TEST(rsvc_net)
{
    setenv("EL71_RSVC_NET_LOOPBACK", "1", 1);
    srv_tcp = socket(AF_INET, SOCK_STREAM, 0);
    srv_udp = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(0x7F000001) };
    socklen_t al = sizeof a;
    bind(srv_tcp, (struct sockaddr *)&a, sizeof a);
    listen(srv_tcp, 1);
    getsockname(srv_tcp, (struct sockaddr *)&a, &al);
    uint16_t tport = ntohs(a.sin_port);
    a.sin_port = 0;
    bind(srv_udp, (struct sockaddr *)&a, sizeof a);
    al = sizeof a;
    getsockname(srv_udp, (struct sockaddr *)&a, &al);
    char dns[32];
    snprintf(dns, sizeof dns, "127.0.0.1:%u", ntohs(a.sin_port));
    setenv("EL71_RSVC_DNS", dns, 1);
    pthread_t th;
    pthread_create(&th, NULL, srv_thread, NULL);

    int32_t s = call(RSVC_NET_SOCKET, RSVC_SOCK_TCP, 0, 0);
    CHECK(s >= 0);
    CHECK_EQ(call(RSVC_NET_SOCKET, 3, 0, 0), -RSVC_EINVAL);
    CHECK_EQ(call(RSVC_NET_CONNECT, s, htonl(0xE0000001), 80), -RSVC_EACCES);   /* multicast */
    CHECK_EQ(call(RSVC_NET_CONNECT, s, htonl(0xFFFFFFFF), 80), -RSVC_EACCES);   /* broadcast */
    CHECK_EQ(call(RSVC_NET_CONNECT, s, 0, 80), -RSVC_EACCES);
    int32_t rc = call(RSVC_NET_CONNECT, s, htonl(0x7F000001), tport);
    CHECK(rc == 0 || rc == -RSVC_EINPROGRESS);
    int32_t ev = 0;
    for (int i = 0; i < 200 && !(ev & RSVC_POLLOUT); i++) { ev = call(RSVC_NET_POLL, s, RSVC_POLLOUT, 0); usleep(5000); }
    CHECK(ev & RSVC_POLLOUT);
    CHECK_EQ(call(RSVC_NET_ERROR, s, 0, 0), 0);
    memcpy(P(BUF), "hello", 5);
    CHECK_EQ(call(RSVC_NET_SEND, s, BUF, 5), 5);
    CHECK_EQ(call(RSVC_NET_SEND, s, 0x10000000u, 5), -RSVC_EFAULT);
    rc = -RSVC_EAGAIN;
    for (int i = 0; i < 400 && rc == -RSVC_EAGAIN; i++) { rc = call(RSVC_NET_RECV, s, BUF2, 64); if (rc == -RSVC_EAGAIN) usleep(5000); }
    CHECK_EQ(rc, 5);
    CHECK(!memcmp(P(BUF2), "Eello", 5));
    rc = -RSVC_EAGAIN;
    for (int i = 0; i < 400 && rc == -RSVC_EAGAIN; i++) { rc = call(RSVC_NET_RECV, s, BUF2, 64); if (rc == -RSVC_EAGAIN) usleep(5000); }
    CHECK_EQ(rc, 0);                                                               /* peer closed */
    CHECK_EQ(call(RSVC_NET_RECV, s, 0xA0000000u, 64), -RSVC_EFAULT);
    CHECK_EQ(call(RSVC_NET_CLOSE, s, 0, 0), 0);
    CHECK_EQ(call(RSVC_NET_CLOSE, s, 0, 0), -RSVC_EBADF);
    /* refused connect -> POLLERR / error */
    s = call(RSVC_NET_SOCKET, RSVC_SOCK_TCP, 0, 0);
    rc = call(RSVC_NET_CONNECT, s, htonl(0x7F000001), 1);
    if (rc == -RSVC_EINPROGRESS) {
        for (int i = 0; i < 200; i++) { ev = call(RSVC_NET_POLL, s, RSVC_POLLOUT, 0); if (ev) break; usleep(5000); }
        CHECK(ev & (RSVC_POLLERR | RSVC_POLLHUP));
        CHECK_EQ(call(RSVC_NET_ERROR, s, 0, 0), -RSVC_ECONNREFUSED);
    } else CHECK_EQ(rc, -RSVC_ECONNREFUSED);
    call(RSVC_NET_CLOSE, s, 0, 0);
    /* DNS */
    int32_t h = call(RSVC_NET_RESOLVE, gstr(STR, "93.184.215.14"), 0, 0);
    CHECK(h >= 0);
    CHECK_EQ(call(RSVC_NET_RESOLVE_GET, h, REQ, 0), 0);
    CHECK_EQ(W(REQ), htonl(0x5DB8D70E));
    h = call(RSVC_NET_RESOLVE, gstr(STR, "test.example"), 0, 0);
    CHECK(h >= 0);
    rc = -RSVC_EAGAIN;
    for (int i = 0; i < 400 && rc == -RSVC_EAGAIN; i++) { rc = call(RSVC_NET_RESOLVE_GET, h, REQ, 0); if (rc == -RSVC_EAGAIN) usleep(5000); }
    CHECK_EQ(rc, 0);
    CHECK_EQ(W(REQ), htonl(0x0A010203));
    h = call(RSVC_NET_RESOLVE, gstr(STR, "nothing.invalid"), 0, 0);
    rc = -RSVC_EAGAIN;
    for (int i = 0; i < 400 && rc == -RSVC_EAGAIN; i++) { rc = call(RSVC_NET_RESOLVE_GET, h, REQ, 0); if (rc == -RSVC_EAGAIN) usleep(5000); }
    CHECK_EQ(rc, -RSVC_ENOENT);
    CHECK_EQ(call(RSVC_NET_RESOLVE_GET, h, REQ, 0), -RSVC_EBADF);
    CHECK_EQ(call(RSVC_NET_RESOLVE, gstr(STR, "bad..name"), 0, 0), -RSVC_EINVAL);
    /* limit */
    int got = 0, ids[17];
    for (int i = 0; i < 17; i++) { ids[i] = call(RSVC_NET_SOCKET, RSVC_SOCK_UDP, 0, 0); if (ids[i] >= 0) got++; }
    CHECK_EQ(got, 16);
    CHECK_EQ(ids[16], -RSVC_EMFILE);
    for (int i = 0; i < 16; i++) call(RSVC_NET_CLOSE, ids[i], 0, 0);
    pthread_join(th, NULL);
    close(srv_tcp);
    close(srv_udp);
    unsetenv("EL71_RSVC_DNS");
}

static uint32_t put(uint32_t at, const void *p, size_t n) { memcpy(P(at), p, n); return at; }

TEST(rsvc_cpu)
{
    /* memcpy / memset */
    for (int i = 0; i < 4096; i++) ((uint8_t *)P(BUF))[i] = (uint8_t)i;
    CHECK_EQ(call(RSVC_CPU_MEMCPY, BUF2, BUF, 4096), 0);
    CHECK(!memcmp(P(BUF2), P(BUF), 4096));
    CHECK_EQ(call(RSVC_CPU_MEMCPY, BUF + 1, BUF, 100), 0);          /* overlapping = memmove */
    CHECK_EQ(((uint8_t *)P(BUF))[100], 99);
    CHECK_EQ(call(RSVC_CPU_MEMSET, BUF2, 0x1A5, 10), 0);
    CHECK_EQ(((uint8_t *)P(BUF2))[9], 0xA5);
    CHECK_EQ(call(RSVC_CPU_MEMCPY, 0x10000000u, BUF, 16), -RSVC_EFAULT);
    CHECK_EQ(call(RSVC_CPU_MEMCPY, BUF, 0x10000000u, 16), -RSVC_EFAULT);
    CHECK_EQ(call(RSVC_CPU_MEMSET, 0xA8FFFFF0u, 0, 0x100), -RSVC_EFAULT);
    /* SHA-256 "abc" (FIPS 180-2) */
    static const uint8_t abc_h[32] = { 0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
                                       0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad };
    CHECK_EQ(call(RSVC_CPU_SHA256, gstr(STR, "abc"), 3, REQ), 0);
    CHECK(!memcmp(P(REQ), abc_h, 32));
    uint32_t ctx = REQ + 0x100;
    CHECK_EQ(call(RSVC_CPU_SHA256_INIT, ctx, 0, 0), 0);
    CHECK_EQ(call(RSVC_CPU_SHA256_ADD, ctx, STR, 1), 0);
    CHECK_EQ(call(RSVC_CPU_SHA256_ADD, ctx, STR + 1, 2), 0);
    CHECK_EQ(call(RSVC_CPU_SHA256_END, ctx, REQ, 0), 0);
    CHECK(!memcmp(P(REQ), abc_h, 32));
    memset(P(ctx), 0xEE, 128);                                     /* a scribbled context: garbage out, no crash */
    CHECK_EQ(call(RSVC_CPU_SHA256_ADD, ctx, STR, 3), 0);
    CHECK_EQ(call(RSVC_CPU_SHA256_END, ctx, REQ, 0), 0);
    /* X25519, RFC 7748 6.1 */
    static const uint8_t a_priv[32] = { 0x77, 0x07, 0x6d, 0x0a, 0x73, 0x18, 0xa5, 0x7d, 0x3c, 0x16, 0xc1, 0x72, 0x51, 0xb2, 0x66, 0x45,
                                        0xdf, 0x4c, 0x2f, 0x87, 0xeb, 0xc0, 0x99, 0x2a, 0xb1, 0x77, 0xfb, 0xa5, 0x1d, 0xb9, 0x2c, 0x2a };
    static const uint8_t a_pub[32] = { 0x85, 0x20, 0xf0, 0x09, 0x89, 0x30, 0xa7, 0x54, 0x74, 0x8b, 0x7d, 0xdc, 0xb4, 0x3e, 0xf7, 0x5a,
                                       0x0d, 0xbf, 0x3a, 0x0d, 0x26, 0x38, 0x1a, 0xf4, 0xeb, 0xa4, 0xa9, 0x8e, 0xaa, 0x9b, 0x4e, 0x6a };
    static const uint8_t b_pub[32] = { 0xde, 0x9e, 0xdb, 0x7d, 0x7b, 0x7d, 0xc1, 0xb4, 0xd3, 0x5b, 0x61, 0xc2, 0xec, 0xe4, 0x35, 0x37,
                                       0x3f, 0x83, 0x43, 0xc8, 0x5b, 0x78, 0x67, 0x4d, 0xad, 0xfc, 0x7e, 0x14, 0x6f, 0x88, 0x2b, 0x4f };
    static const uint8_t shared[32] = { 0x4a, 0x5d, 0x9d, 0x5b, 0xa4, 0xce, 0x2d, 0xe1, 0x72, 0x8e, 0x3b, 0xf4, 0x80, 0x35, 0x0f, 0x25,
                                        0xe0, 0x7e, 0x21, 0xc9, 0x47, 0xd1, 0x9e, 0x33, 0x76, 0xf0, 0x9b, 0x3c, 0x1e, 0x16, 0x17, 0x42 };
    uint32_t K = put(BUF + 0x100, a_priv, 32), U = put(BUF + 0x200, b_pub, 32), O = BUF + 0x300;
    CHECK_EQ(call(RSVC_CPU_X25519, O, K, 0), 0);
    CHECK(!memcmp(P(O), a_pub, 32));
    CHECK_EQ(call(RSVC_CPU_X25519, O, K, U), 0);
    CHECK(!memcmp(P(O), shared, 32));
    if (memcmp(P(O), shared, 32)) { for (int i = 0; i < 32; i++) printf("%02x", ((uint8_t *)P(O))[i]); printf(" <- got\n"); }
    memset(P(U), 0, 32);
    CHECK_EQ(call(RSVC_CPU_X25519, O, K, U), -RSVC_EINVAL);        /* low-order point */
    CHECK_EQ(call(RSVC_CPU_X25519, 0xA0000000u, K, 0), -RSVC_EFAULT);
    struct timespec t0, t1;
    put(BUF + 0x200, b_pub, 32);
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < 20; i++) call(RSVC_CPU_X25519, O, K, U);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    printf("  x25519: %.2f ms/op (this host)\n", ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / 1e6 / 20);
    /* ECDSA P-256 verify */
    rsvc_ecdsa_t *e = P(REQ);
    e->hash = put(BUF + 0x1000, v_p256_hash, 32), e->hash_len = 32;
    e->pub = put(BUF + 0x1100, v_p256_pub, 65), e->pub_len = 65;
    e->sig = put(BUF + 0x1200, v_p256_sig, 64), e->sig_len = 64;
    CHECK_EQ(call(RSVC_CPU_P256_VERIFY, REQ, 0, 0), 1);
    ((uint8_t *)P(BUF + 0x1000))[3] ^= 1;
    CHECK_EQ(call(RSVC_CPU_P256_VERIFY, REQ, 0, 0), 0);
    ((uint8_t *)P(BUF + 0x1000))[3] ^= 1;
    e->sig_len = 70;
    CHECK_EQ(call(RSVC_CPU_P256_VERIFY, REQ, 0, 0), -RSVC_EINVAL);
    e->sig_len = 64, e->pub = 0x10000000u;
    CHECK_EQ(call(RSVC_CPU_P256_VERIFY, REQ, 0, 0), -RSVC_EFAULT);
    e->pub = BUF + 0x1100;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < 10; i++) call(RSVC_CPU_P256_VERIFY, REQ, 0, 0);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    printf("  p256 verify: %.2f ms/op (this host)\n", ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / 1e6 / 10);
    /* AEAD: AES-GCM and ChaCha20-Poly1305, seal and open */
    rsvc_aead_t *ad = P(REQ);
    uint32_t D = BUF + 0x2000, T = BUF + 0x2100;
    for (int alg = 1; alg <= 2; alg++) {
        bool gcm = alg == RSVC_AEAD_AES_GCM;
        memset(ad, 0, sizeof *ad);
        ad->alg = alg, ad->encrypt = 1;
        ad->key = put(BUF + 0x2200, gcm ? v_gcm_key : v_cc_key, gcm ? 16 : 32), ad->key_len = gcm ? 16 : 32;
        ad->iv = put(BUF + 0x2300, gcm ? v_gcm_iv : v_cc_iv, 12), ad->iv_len = 12;
        ad->aad = put(BUF + 0x2400, v_gcm_aad, sizeof v_gcm_aad), ad->aad_len = sizeof v_gcm_aad;
        ad->data = put(D, v_gcm_pt, sizeof v_gcm_pt), ad->data_len = sizeof v_gcm_pt;
        ad->tag = T;
        CHECK_EQ(call(RSVC_CPU_AEAD, REQ, 0, 0), 0);
        CHECK(!memcmp(P(D), gcm ? v_gcm_ct : v_cc_ct, sizeof v_gcm_pt));
        CHECK(!memcmp(P(T), gcm ? v_gcm_tag : v_cc_tag, 16));
        ad->encrypt = 0;
        CHECK_EQ(call(RSVC_CPU_AEAD, REQ, 0, 0), 0);
        CHECK(!memcmp(P(D), v_gcm_pt, sizeof v_gcm_pt));
        put(D, gcm ? v_gcm_ct : v_cc_ct, sizeof v_gcm_pt);
        ((uint8_t *)P(T))[0] ^= 1;
        CHECK_EQ(call(RSVC_CPU_AEAD, REQ, 0, 0), -RSVC_EBADMSG);
        CHECK(!memcmp(P(D), gcm ? v_gcm_ct : v_cc_ct, sizeof v_gcm_pt));     /* untouched */
        ad->key_len = 20;
        CHECK_EQ(call(RSVC_CPU_AEAD, REQ, 0, 0), -RSVC_EINVAL);
    }
    /* inflate: zlib, raw, gzip, stored; too small out; corrupt */
    rsvc_inflate_t *z = P(REQ);
    const struct { const uint8_t *d; uint32_t n; uint32_t fmt; } zs[] = {
        { v_zlib, sizeof v_zlib, RSVC_INFLATE_ZLIB }, { v_raw, sizeof v_raw, RSVC_INFLATE_RAW },
        { v_gzip, sizeof v_gzip, RSVC_INFLATE_GZIP }, { v_stored, sizeof v_stored, RSVC_INFLATE_ZLIB } };
    for (unsigned i = 0; i < 4; i++) {
        memset(z, 0, sizeof *z);
        z->in = put(BUF, zs[i].d, zs[i].n), z->in_len = zs[i].n;
        z->out = BUF2, z->out_cap = 65536, z->format = zs[i].fmt;
        memset(P(BUF2), 0, sizeof v_plain);
        CHECK_EQ(call(RSVC_CPU_INFLATE, REQ, 0, 0), 0);
        CHECK_EQ(z->out_len, sizeof v_plain);
        CHECK_EQ(z->in_used, zs[i].n);
        CHECK(!memcmp(P(BUF2), v_plain, sizeof v_plain));
    }
    z->in = put(BUF, v_zlib, sizeof v_zlib), z->in_len = sizeof v_zlib, z->format = RSVC_INFLATE_ZLIB;
    z->out_cap = 1000;
    CHECK_EQ(call(RSVC_CPU_INFLATE, REQ, 0, 0), -RSVC_ENOSPC);
    CHECK(z->out_len <= 1000 && z->out_len > 500);
    z->out_cap = 65536;
    z->in_len = sizeof v_zlib / 2;
    CHECK_EQ(call(RSVC_CPU_INFLATE, REQ, 0, 0), -RSVC_EBADMSG);
    srand(5);
    for (int k = 0; k < 200; k++) {                                  /* random corruption: never crashes, never overruns */
        put(BUF, v_zlib, sizeof v_zlib);
        for (int m = 0; m < 4; m++) ((uint8_t *)P(BUF))[2 + rand() % (sizeof v_zlib - 2)] ^= (uint8_t)(1 + rand() % 255);
        z->in_len = sizeof v_zlib, z->out_cap = 3000;
        memset(P(BUF2 + 3000), 0x77, 16);
        int32_t rc = call(RSVC_CPU_INFLATE, REQ, 0, 0);
        CHECK(rc == 0 || rc == -RSVC_EBADMSG || rc == -RSVC_ENOSPC);
        CHECK(z->out_len <= 3000);
        CHECK_EQ(*(uint32_t *)P(BUF2 + 3000), 0x77777777u);
    }
    z->out_cap = 32u << 20;
    CHECK_EQ(call(RSVC_CPU_INFLATE, REQ, 0, 0), -RSVC_EINVAL);
    /* async: X25519 + inflate jobs on the worker, results only after JOB_POLL */
    rsvc_job_t *j1 = P(REQ + 0x400), *j2 = P(REQ + 0x440);
    K = put(BUF2 + 0x10100, a_priv, 32), U = put(BUF2 + 0x10200, b_pub, 32), O = BUF2 + 0x10300;
    memset(P(O), 0, 32);
    memset(j1, 0, sizeof *j1);
    j1->op = RSVC_CPU_X25519, j1->a[0] = O, j1->a[1] = K, j1->a[2] = U;
    CHECK_EQ(call(RSVC_CPU_SUBMIT, REQ + 0x400, 0, 0), 0);
    CHECK_EQ(call(RSVC_CPU_SUBMIT, REQ + 0x400, 0, 0), -RSVC_EBUSY);   /* same struct twice */
    z->in = put(BUF, v_gzip, sizeof v_gzip), z->in_len = sizeof v_gzip, z->format = RSVC_INFLATE_GZIP;
    z->out = BUF2, z->out_cap = 65536;
    memset(P(BUF2), 0, sizeof v_plain);
    memset(j2, 0, sizeof *j2);
    j2->op = RSVC_CPU_INFLATE, j2->a[0] = REQ;
    CHECK_EQ(call(RSVC_CPU_SUBMIT, REQ + 0x440, 0, 0), 0);
    memset(P(BUF), 0, sizeof v_gzip);                                /* inputs were copied at SUBMIT */
    int32_t r1 = -RSVC_EAGAIN, r2 = -RSVC_EAGAIN;
    for (int i = 0; i < 1000 && (r1 == -RSVC_EAGAIN || r2 == -RSVC_EAGAIN); i++) {
        if (r1 == -RSVC_EAGAIN) r1 = call(RSVC_CPU_JOB_POLL, REQ + 0x400, 0, 0);
        if (r2 == -RSVC_EAGAIN) r2 = call(RSVC_CPU_JOB_POLL, REQ + 0x440, 0, 0);
        usleep(2000);
    }
    CHECK_EQ(r1, 0);
    CHECK_EQ(j1->result, 0);
    CHECK(!memcmp(P(O), shared, 32));
    CHECK_EQ(r2, 0);
    CHECK_EQ(z->out_len, sizeof v_plain);
    CHECK(!memcmp(P(BUF2), v_plain, sizeof v_plain));
    CHECK_EQ(call(RSVC_CPU_JOB_POLL, REQ + 0x400, 0, 0), -RSVC_EINVAL);  /* already collected */
    j1->op = RSVC_CPU_MEMCPY;
    CHECK_EQ(call(RSVC_CPU_SUBMIT, REQ + 0x400, 0, 0), -RSVC_EINVAL);
    /* 8 in flight, the 9th is refused */
    rsvc_job_t *js = P(REQ + 0x800);
    int ok = 0, busy = 0;
    for (int i = 0; i < 9; i++) {
        memset(&js[i], 0, sizeof js[i]);
        js[i].op = RSVC_CPU_X25519, js[i].a[0] = O, js[i].a[1] = K, js[i].a[2] = U;
        int32_t rc = call(RSVC_CPU_SUBMIT, REQ + 0x800 + i * sizeof(rsvc_job_t), 0, 0);
        if (rc == 0) ok++; else if (rc == -RSVC_EBUSY) busy++;
    }
    CHECK_EQ(ok, 8);
    CHECK_EQ(busy, 1);
    for (int i = 0; i < 8; i++) {
        int32_t rc = -RSVC_EAGAIN;
        for (int k = 0; k < 2000 && rc == -RSVC_EAGAIN; k++) { rc = call(RSVC_CPU_JOB_POLL, REQ + 0x800 + i * sizeof(rsvc_job_t), 0, 0); if (rc == -RSVC_EAGAIN) usleep(1000); }
        CHECK_EQ(rc, 0);
    }
}
