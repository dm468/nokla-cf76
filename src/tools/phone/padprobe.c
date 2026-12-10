/* padprobe.c — standalone test of the runner's BLE gamepad code (runner/src/dev/btpad.c + btpad_hid.c) on the
 * Nokia without EL71: raw HCI over /dev/smd3 + /dev/smd2 (KaiOS BT HAL must not run), Reset, then btpad connects
 * the KaiOS-bonded pad; key events are printed.  Reset at exit.  Run as root:
 *   padprobe [seconds]        (env as the runner: EL71_PAD_*, EL71_PAD_LOG=1 for every packet)
 * Build: see tools/phone/padprobe.sh (static, links the runner sources). */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "btpad.h"
#include "log.h"

int log_level = LOG_INFO;
static double t0;
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }
void log_msg(int lvl, const char *cat, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    printf("%8.3f %s ", now() - t0, cat);
    vprintf(fmt, ap);
    printf("\n");
    fflush(stdout);
    va_end(ap);
}
void key_event(int code, int down) { printf("%8.3f KEY %03x %s\n", now() - t0, code, down ? "down" : "up"); fflush(stdout); }

static int fc = -1, fa = -1;
static void w_cmd(const uint8_t *c, unsigned n) { if (write(fc, c, n) != (ssize_t)n) printf("smd3 write: %s\n", strerror(errno)); }
static void w_acl(const uint8_t *a, unsigned n) { if (write(fa, a, n) != (ssize_t)n) printf("smd2 write: %s\n", strerror(errno)); }
static const btpad_io_t io = { w_cmd, w_acl };
static volatile int stop;
static void on_sig(int s) { (void)s; stop = 1; }

static void sync_reset(void)
{
    uint8_t r[3] = { 0x03, 0x0C, 0 }, b[300];
    if (write(fc, r, 3) != 3) return;
    for (int i = 0; i < 20; i++) {
        struct pollfd p = { fc, POLLIN, 0 };
        if (poll(&p, 1, 100) > 0 && read(fc, b, sizeof b) >= 6 && b[0] == 0x0E && b[3] == 0x03 && b[4] == 0x0C) {
            printf("reset ok\n");
            return;
        }
    }
    printf("reset: no answer\n");
}

int main(int argc, char **argv)
{
    t0 = now();
    int secs = argc > 1 ? atoi(argv[1]) : 120;
    fc = open("/dev/smd3", O_RDWR | O_NOCTTY | O_NONBLOCK);
    fa = open("/dev/smd2", O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fc < 0 || fa < 0) { printf("open smd: %s\n", strerror(errno)); return 1; }
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    uint8_t b[2100];
    for (int i = 0; i < 5; i++) { struct pollfd p = { fc, POLLIN, 0 }; if (poll(&p, 1, 50) > 0 && read(fc, b, sizeof b) < 0) {} }
    sync_reset();
    if (!btpad_init(&io)) { printf("btpad: not enabled\n"); sync_reset(); return 1; }
    btpad_start();
    uint32_t lastseq = 0;
    while (!stop && now() - t0 < secs) {
        struct pollfd pf[2] = { { fc, POLLIN, 0 }, { fa, POLLIN, 0 } };
        int r = poll(pf, 2, 100);
        struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
        btpad_tick((uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec);
        if (r <= 0) continue;
        if (pf[0].revents & POLLIN) {
            int n = (int)read(fc, b, sizeof b);
            for (int o = 0; n > 0 && o + 2 <= n;) {
                unsigned len = 2u + b[o + 1];
                if (o + (int)len > n) break;
                uint8_t e[260];
                memcpy(e, b + o, len);
                if (!btpad_on_event(e, &len)) {
                    printf("%8.3f evt(host) %u:", now() - t0, len);
                    for (unsigned i = 0; i < len && i < 24; i++) printf(" %02x", e[i]);
                    printf("\n");
                }
                o += 2 + b[o + 1];
            }
        }
        if (pf[1].revents & POLLIN) {
            int n = (int)read(fa, b, sizeof b);
            for (int o = 0; n > 0 && o + 4 <= n;) {
                int len = 4 + (b[o + 2] | b[o + 3] << 8);
                if (o + len > n) break;
                if (!btpad_on_acl(b + o, (unsigned)len)) printf("acl for another handle\n");
                o += len;
            }
        }
        btpad_snapshot_t s;
        btpad_snapshot(&s);
        if (s.seq != lastseq && s.seq % 100 == 0)
            printf("%8.3f seq %u buttons %06x L %d,%d R %d,%d T %u,%u bat %d\n", now() - t0, s.seq, s.s.buttons, s.s.lx,
                   s.s.ly, s.s.rx, s.s.ry, s.s.lt, s.s.rt, s.battery);
        lastseq = s.seq;
    }
    btpad_fini();
    sync_reset();
    close(fc); close(fa);
    printf("padprobe done\n");
    return 0;
}
