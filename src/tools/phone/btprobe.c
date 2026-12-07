/* btprobe.c — Nokia 2780 (Pronto/WCNSS) raw HCI over SMD probe: /dev/smd3 = HCI commands/events,
 * /dev/smd2 = ACL (no H4 indicator byte on either).  Sends Reset, Read BD_ADDR, Read Local Version and an
 * optional inquiry, printing every event.  Run as root with the KaiOS BT HAL not running.
 *   btprobe [inquiry_seconds]                (build: arm-linux-gnueabihf-gcc -static -O2 -o btprobe btprobe.c) */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static int fc = -1, fa = -1;

static double now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void hex(const char *tag, const unsigned char *b, int n)
{
    printf("%s %3d:", tag, n);
    for (int i = 0; i < n && i < 64; i++) printf(" %02x", b[i]);
    printf(n > 64 ? " ...\n" : "\n");
    fflush(stdout);
}

static void cmd(unsigned op, const unsigned char *p, int n)
{
    unsigned char b[260] = { op & 0xFF, op >> 8, n };
    memcpy(b + 3, p, n);
    hex("cmd", b, n + 3);
    if (write(fc, b, n + 3) != n + 3) printf("write: %s\n", strerror(errno));
}

static void pump(double secs, int stop_evt)
{
    double end = now() + secs;
    while (now() < end) {
        struct pollfd pf[2] = { { fc, POLLIN, 0 }, { fa, POLLIN, 0 } };
        int r = poll(pf, 2, 100);
        if (r <= 0) continue;
        unsigned char b[2048];
        if (pf[0].revents & POLLIN) {
            int n = read(fc, b, sizeof b);
            if (n > 0) { hex("evt", b, n); if (stop_evt && b[0] == stop_evt) return; }
        }
        if (pf[1].revents & POLLIN) {
            int n = read(fa, b, sizeof b);
            if (n > 0) hex("acl", b, n);
        }
    }
}

int main(int argc, char **argv)
{
    int inq = argc > 1 ? atoi(argv[1]) : 0;
    fc = open("/dev/smd3", O_RDWR | O_NOCTTY | O_NONBLOCK);
    fa = open("/dev/smd2", O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fc < 0 || fa < 0) { printf("open smd: %s\n", strerror(errno)); return 1; }
    pump(0.3, 0);                                   /* stale bytes */
    cmd(0x0C03, NULL, 0); pump(2, 0x0E);            /* Reset */
    cmd(0x1009, NULL, 0); pump(1, 0x0E);            /* Read BD_ADDR */
    cmd(0x1001, NULL, 0); pump(1, 0x0E);            /* Read Local Version */
    cmd(0x1005, NULL, 0); pump(1, 0x0E);            /* Read Buffer Size */
    if (inq) {
        unsigned char p[5] = { 0x33, 0x8B, 0x9E, (unsigned char)((inq * 100 + 127) / 128), 0 };
        cmd(0x0401, p, 5); pump(inq + 3, 0x01);     /* Inquiry until Inquiry Complete */
    }
    cmd(0x0C03, NULL, 0); pump(1, 0x0E);            /* leave the controller reset */
    close(fc); close(fa);
    return 0;
}
