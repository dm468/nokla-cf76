/* evinj.c — M2-T5 test injector for the el71run evdev backend (phone).  Nobody presses the Nokia keys during the
 * automated tests, and events written into a GRABBED /dev/input node by another process are dropped by the
 * kernel (input_inject_event only passes the grabbing handle), so this tool creates a uinput device named
 * "el71n-inject" with the Nokia 2780 key codes + 249 (hall flip) — el71run --evdev opens it (no grab) next to
 * the real, grabbed devices and treats its events exactly like theirs.
 *
 *   evinj SCRIPT OUTDIR        create the device, play SCRIPT, destroy the device
 *   evinj -w FILE SCRIPT OUTDIR   same, but first wait (<= 60 s) until FILE exists (e.g. the runner log)
 * Script lines (a line starting with '#' is a comment; no trailing comments):
 *   wait S                sleep S seconds (fractions ok)
 *   key NAME [HOLD_S]     press, hold (default 0.15 s), release
 *   down NAME | up NAME   raw press / release
 *   flip close|open       key 249 down (closed) / up (open)
 *   shot NAME             read back /dev/graphics/fb0 (240 lines x 512 bytes x 320) -> OUTDIR/NN-NAME.raw
 *   nodekey DEV NAME 0|1  write EV_KEY + SYN_REPORT straight into a real node (e.g. /dev/input/event2 flip 1):
 *                         reaches readers that did not grab it (the hall node; everything with --evdev-nograb);
 *                         dropped by the kernel if another process grabbed DEV (negative test of the grab)
 *   log TEXT              print to stdout
 *   waitexit S            wait up to S s until no process named el71run exists (prints the time it took)
 * NAME: 0-9 star pound up down left right ok lsoft rsoft call end back menu volup voldown prog1 xbox, or a number.
 * Build: arm-linux-gnueabihf-gcc -O2 -static -o evinj evinj.c (runner/Makefile target `evinj`). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <linux/input.h>
#include <linux/uinput.h>

static int ufd = -1;
static double t0;

static double now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void msleep(double s)
{
    if (s <= 0) return;
    struct timespec ts = { (time_t)s, (long)((s - (time_t)s) * 1e9) };
    while (nanosleep(&ts, &ts) && errno == EINTR) { }
}

static const struct { const char *n; int c; } names[] = {
    { "1", KEY_1 }, { "2", KEY_2 }, { "3", KEY_3 }, { "4", KEY_4 }, { "5", KEY_5 }, { "6", KEY_6 }, { "7", KEY_7 },
    { "8", KEY_8 }, { "9", KEY_9 }, { "0", KEY_0 }, { "star", 522 }, { "*", 522 }, { "pound", 523 }, { "hash", 523 },
    { "#", 523 }, { "up", KEY_UP }, { "down", KEY_DOWN }, { "left", KEY_LEFT }, { "right", KEY_RIGHT },
    { "ok", KEY_OK }, { "lsoft", KEY_OPTION }, { "rsoft", KEY_INFO }, { "call", KEY_SEND }, { "end", KEY_POWER },
    { "power", KEY_POWER }, { "back", KEY_BACK }, { "menu", KEY_MENU }, { "volup", KEY_VOLUMEUP },
    { "voldown", KEY_VOLUMEDOWN }, { "prog1", KEY_PROG1 }, { "flip", 249 },
    { "xbox", KEY_HOMEPAGE },   /* el71run: the gamepad's Xbox button (overlay trigger test hook) */
};

static int code_of(const char *s)
{
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++)
        if (!strcasecmp(names[i].n, s)) return names[i].c;
    char *e;
    long v = strtol(s, &e, 0);
    return *e || v <= 0 || v >= KEY_CNT ? -1 : (int)v;
}

static void emit(int type, int code, int val)
{
    struct input_event ev;
    memset(&ev, 0, sizeof ev);
    ev.type = type; ev.code = code; ev.value = val;
    if (write(ufd, &ev, sizeof ev) != sizeof ev) perror("evinj: write");
}

static void keyev(int code, int down)
{
    emit(EV_KEY, code, down);
    emit(EV_SYN, SYN_REPORT, 0);
    printf("evinj %7.2f %s %d\n", now() - t0, down ? "down" : "up", code);
    fflush(stdout);
}

static int runner_alive(void)
{
    DIR *d = opendir("/proc");
    struct dirent *de;
    int found = 0;
    while (d && (de = readdir(d)) && !found) {
        char p[64], comm[32] = "";
        if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
        snprintf(p, sizeof p, "/proc/%.20s/comm", de->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        if (fgets(comm, sizeof comm, f) && !strncmp(comm, "el71run", 7)) found = 1;
        fclose(f);
    }
    if (d) closedir(d);
    return found;
}

static void shot(const char *dir, int n, const char *name)
{
    char path[512];
    snprintf(path, sizeof path, "%s/%02d-%s.raw", dir, n, name);
    int in = open("/dev/graphics/fb0", O_RDONLY), out = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    static char buf[512 * 320];
    ssize_t k = in >= 0 ? read(in, buf, sizeof buf) : -1;
    if (k > 0 && out >= 0 && write(out, buf, k) != k) k = -1;
    if (in >= 0) close(in);
    if (out >= 0) close(out);
    printf("evinj %7.2f shot %s (%zd bytes)\n", now() - t0, path, k);
    fflush(stdout);
}

int main(int argc, char **argv)
{
    const char *waitfile = NULL;
    if (argc >= 3 && !strcmp(argv[1], "-w")) { waitfile = argv[2]; argv += 2; argc -= 2; }
    if (argc != 3) { fprintf(stderr, "usage: evinj [-w FILE] SCRIPT OUTDIR\n"); return 1; }
    FILE *sf = fopen(argv[1], "r");
    if (!sf) { perror(argv[1]); return 1; }
    ufd = open("/dev/uinput", O_WRONLY | O_NONBLOCK | O_CLOEXEC);
    if (ufd < 0) { perror("evinj: /dev/uinput"); return 1; }
    ioctl(ufd, UI_SET_EVBIT, EV_KEY);
    ioctl(ufd, UI_SET_EVBIT, EV_SYN);
    for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) ioctl(ufd, UI_SET_KEYBIT, names[i].c);
    struct uinput_user_dev ud;
    memset(&ud, 0, sizeof ud);
    snprintf(ud.name, sizeof ud.name, "el71n-inject");
    ud.id.bustype = BUS_VIRTUAL; ud.id.vendor = 0x5143; ud.id.product = 0x0071; ud.id.version = 1;
    if (write(ufd, &ud, sizeof ud) != sizeof ud || ioctl(ufd, UI_DEV_CREATE) < 0) { perror("evinj: create"); return 1; }
    t0 = now();
    printf("evinj: device el71n-inject created\n");
    fflush(stdout);
    if (waitfile) {
        while (access(waitfile, F_OK) && now() - t0 < 60) msleep(0.2);
        printf("evinj %7.2f: %s %s\n", now() - t0, waitfile, access(waitfile, F_OK) ? "missing" : "exists");
        t0 = now();
    }
    char line[256];
    int nshot = 0;
    while (fgets(line, sizeof line, sf)) {
        char cmd[32] = "", a[128] = "", b[64] = "";
        int n = sscanf(line, "%31s %127s %63s", cmd, a, b);
        if (n < 1 || cmd[0] == '#') continue;
        if (!strcmp(cmd, "wait")) msleep(atof(a));
        else if (!strcmp(cmd, "key") || !strcmp(cmd, "down") || !strcmp(cmd, "up")) {
            int c = code_of(a);
            if (c < 0) { fprintf(stderr, "evinj: unknown key %s\n", a); continue; }
            if (cmd[0] != 'u') keyev(c, 1);
            if (!strcmp(cmd, "key")) { msleep(n >= 3 ? atof(b) : 0.15); keyev(c, 0); }
            if (!strcmp(cmd, "up")) keyev(c, 0);
        } else if (!strcmp(cmd, "flip")) keyev(249, !strcmp(a, "close"));
        else if (!strcmp(cmd, "nodekey")) {
            char c3[16] = "";
            sscanf(line, "%*s %*s %*s %15s", c3);
            int c = code_of(b), fd = open(a, O_WRONLY | O_CLOEXEC);
            if (c < 0 || fd < 0) { fprintf(stderr, "evinj: nodekey %s %s: bad key or %s\n", a, b, strerror(errno)); if (fd >= 0) close(fd); continue; }
            struct input_event ev[2];
            memset(ev, 0, sizeof ev);
            ev[0].type = EV_KEY; ev[0].code = c; ev[0].value = atoi(c3);
            ev[1].type = EV_SYN; ev[1].code = SYN_REPORT;
            ssize_t k = write(fd, ev, sizeof ev);
            close(fd);
            printf("evinj %7.2f nodekey %s %d %d (%zd)\n", now() - t0, a, c, atoi(c3), k);
            fflush(stdout);
        }
        else if (!strcmp(cmd, "shot")) shot(argv[2], ++nshot, a);
        else if (!strcmp(cmd, "log")) { printf("evinj %7.2f log %s", now() - t0, line + 4); fflush(stdout); }
        else if (!strcmp(cmd, "waitexit")) {
            double t1 = now(), lim = atof(a);
            while (runner_alive() && now() - t1 < lim) msleep(0.1);
            printf("evinj %7.2f waitexit: el71run %s after %.2f s\n", now() - t0, runner_alive() ? "STILL RUNNING" : "gone", now() - t1);
            fflush(stdout);
        } else fprintf(stderr, "evinj: unknown command %s\n", cmd);
    }
    ioctl(ufd, UI_DEV_DESTROY);
    close(ufd);
    printf("evinj %7.2f: done, device destroyed\n", now() - t0);
    return 0;
}
