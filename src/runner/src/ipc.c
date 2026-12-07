/* ipc.c — headless frontends (ipc.h, M1-T9): --png frame dumps, frame snapshot for other threads, --ipc TCP
 * server (elfloader3-linux common/IpcProto.h), exit requests from helper threads. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <signal.h>
#include <pthread.h>
#include <poll.h>
#include <time.h>
#include <netdb.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/eventfd.h>
#include <sys/syscall.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include "ipc.h"
#include "input.h"
#include "display.h"
#include "timers.h"
#include "log.h"

int ipc_png_all;
const char *ipc_scn_path;
static const char *png_dir;
static uint64_t last_png_ns;

/* ---------------- frame snapshot (written by thread F in the display listener) ---------------- */
static pthread_mutex_t snap_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t snap_cv = PTHREAD_COND_INITIALIZER;
static uint16_t snap[LCD_W * LCD_H];
static uint32_t snap_frames;
static rect_t ipc_dirty;              /* accumulated for the IPC client */
static int frame_efd = -1;            /* eventfd: "new frame" for the IPC thread */

static void rect_union(rect_t *a, rect_t b)
{
    if (b.x0 >= b.x1 || b.y0 >= b.y1) return;
    if (a->x0 >= a->x1) { *a = b; return; }
    if (b.x0 < a->x0) a->x0 = b.x0;
    if (b.y0 < a->y0) a->y0 = b.y0;
    if (b.x1 > a->x1) a->x1 = b.x1;
    if (b.y1 > a->y1) a->y1 = b.y1;
}

static void snap_listener(const display_t *d, rect_t dirty)
{
    pthread_mutex_lock(&snap_mu);
    int w = d->w < LCD_W ? d->w : LCD_W, h = d->h < LCD_H ? d->h : LCD_H;
    int y0 = dirty.y0 < 0 ? 0 : dirty.y0, y1 = dirty.y1 > h ? h : dirty.y1;
    for (int y = y0; y < y1; y++) memcpy(&snap[y * LCD_W], &d->pix[y * d->stride], w * 2);
    snap_frames = d->frames;
    rect_union(&ipc_dirty, dirty);
    pthread_cond_broadcast(&snap_cv);
    pthread_mutex_unlock(&snap_mu);
    if (frame_efd >= 0) { uint64_t one = 1; if (write(frame_efd, &one, 8) < 0) { /* full: already pending */ } }
}

uint32_t ipc_snapshot(uint16_t *dst)
{
    pthread_mutex_lock(&snap_mu);
    uint32_t n = snap_frames;
    if (n) memcpy(dst, snap, sizeof snap);
    pthread_mutex_unlock(&snap_mu);
    if (!n) {                                   /* no frame_done yet: live shadow frame (may be torn) */
        const display_t *d = display_get();
        for (int y = 0; y < LCD_H && y < d->h; y++) memcpy(&dst[y * LCD_W], &d->pix[y * d->stride], LCD_W * 2);
    }
    return n;
}

uint32_t ipc_wait_frame(uint32_t after, int timeout_ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += timeout_ms / 1000;
    ts.tv_nsec += (timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    pthread_mutex_lock(&snap_mu);
    while (snap_frames <= after)
        if (pthread_cond_timedwait(&snap_cv, &snap_mu, &ts) == ETIMEDOUT) break;
    uint32_t n = snap_frames;
    pthread_mutex_unlock(&snap_mu);
    return n;
}

/* ---------------- PNG dumps ---------------- */
void ipc_png_dump(const char *name)
{
    if (!png_dir) return;
    char path[512];
    snprintf(path, sizeof path, "%s/%s", png_dir, name);
    if (display_write_png(path)) LOGE("ipc", "png write %s failed", path);
    else LOGD("ipc", "wrote %s", path);
}

static void on_frame(const display_t *d, rect_t dirty)
{
    (void)dirty;
    uint64_t now = host_now_ns();
    if (ipc_png_all) {
        char name[64];
        snprintf(name, sizeof name, "frame-%05u.png", d->frames);
        ipc_png_dump(name);
    }
    if (now - last_png_ns >= 1000000000ull) {
        last_png_ns = now;
        ipc_png_dump("last.png");
    }
}

static void at_exit_png(void) { ipc_png_dump("last.png"); }

/* ---------------- exit requests ---------------- */
static volatile int exit_code;

static void on_exit_req(int sig)
{
    (void)sig;
    LOGI("ipc", "exit requested (code %d)", exit_code);
    runner_exit(exit_code);
}

void ipc_request_exit(int code)
{
    exit_code = code;
    /* thread F is the main thread (tid == pid); SIGUSR2 is blocked in the helper threads */
    syscall(SYS_tgkill, getpid(), getpid(), SIGUSR2);
}

/* helper threads must not take asynchronous signals meant for thread F: created with everything blocked
 * except synchronous faults */
int ipc_spawn(const char *name, void *(*fn)(void *), void *arg)
{
    sigset_t all, old;
    sigfillset(&all);
    sigdelset(&all, SIGSEGV);
    sigdelset(&all, SIGBUS);
    sigdelset(&all, SIGILL);
    sigdelset(&all, SIGFPE);
    pthread_sigmask(SIG_BLOCK, &all, &old);
    pthread_t th;
    pthread_attr_t at;
    pthread_attr_init(&at);
    pthread_attr_setstacksize(&at, 256 * 1024);
    pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    int rc = pthread_create(&th, &at, fn, arg);
    pthread_attr_destroy(&at);
    pthread_sigmask(SIG_SETMASK, &old, NULL);
    if (!rc) pthread_setname_np(th, name);
    return rc;
}

/* ---------------- IpcProto keys ---------------- */
/* enum IpcKeyCode indices (elfloader3-linux common/IpcProto.h) */
enum {
    IK_ESCAPE = 0, IK_BACKSPACE = 3, IK_RETURN = 4, IK_ENTER = 5, IK_INSERT = 6, IK_DELETE = 7, IK_HOME = 12,
    IK_END = 13, IK_LEFT = 14, IK_UP = 15, IK_RIGHT = 16, IK_DOWN = 17, IK_PAGE_UP = 18, IK_PAGE_DOWN = 19,
    IK_F1 = 28, IK_F2, IK_F3, IK_F4, IK_F5, IK_F6, IK_F7, IK_F8,
    IK_NUMBER_SIGN = 74, IK_ASTERISK = 81, IK_PLUS = 82, IK_MINUS = 84, IK_SLASH = 86, IK_0 = 87, IK_9 = 96,
    IK_VOLUME_DOWN = 292, IK_VOLUME_UP = 294, IK_MEDIA_TOGGLE_PLAY_PAUSE = 306, IK_MUSIC = 407, IK_CALL = 446,
    IK_CAMERA = 447, IK_CONTEXT1 = 449, IK_CONTEXT2 = 450, IK_HANGUP = 454, IK_SELECT = 456,
};
enum { IPC_CMD_SCREEN = 0, IPC_CMD_REDRAW = 1, IPC_CMD_KEY_EVENT = 2 };
enum { IPC_KEY_PRESS = 0, IPC_KEY_RELEASE = 1, IPC_KEY_REPEAT = 2 };
#define IPC_KEYPAD_MODIFIER (1 << 5)

int ipc_key_to_el71(uint32_t k, uint32_t mods)
{
    static const int digit[10] = { EKEY_0, EKEY_1, EKEY_2, EKEY_3, EKEY_4, EKEY_5, EKEY_6, EKEY_7, EKEY_8, EKEY_9 };
    static const int keypad_digit[10] = { EKEY_0, EKEY_7, EKEY_8, EKEY_9, EKEY_4, EKEY_5, EKEY_6, EKEY_1, EKEY_2, EKEY_3 };
    if (k >= IK_0 && k <= IK_9)   /* numeric keypad: phone layout (elfloader3-linux mmi.cpp) */
        return (mods & IPC_KEYPAD_MODIFIER) ? keypad_digit[k - IK_0] : digit[k - IK_0];
    switch (k) {
    case IK_INSERT: case IK_F1: case IK_CONTEXT1:            return EKEY_SOFT_LEFT;
    case IK_PAGE_UP: case IK_F2: case IK_CONTEXT2:           return EKEY_SOFT_RIGHT;
    case IK_DELETE: case IK_F3: case IK_CALL:                return EKEY_SEND;
    case IK_PAGE_DOWN: case IK_F4: case IK_ESCAPE: case IK_END: case IK_HANGUP: return EKEY_END_CALL;
    case IK_HOME: case IK_ENTER: case IK_RETURN: case IK_SELECT: return EKEY_NAV_CENTER;
    case IK_UP:    return EKEY_NAV_UP;
    case IK_DOWN:  return EKEY_NAV_DOWN;
    case IK_LEFT:  return EKEY_NAV_LEFT;
    case IK_RIGHT: return EKEY_NAV_RIGHT;
    case IK_PLUS: case IK_VOLUME_UP:     return EKEY_VOL_UP;
    case IK_MINUS: case IK_VOLUME_DOWN:  return EKEY_VOL_DOWN;
    case IK_F5: case IK_MUSIC:           return EKEY_MUSIC;        /* pmb887x-emu keyboard.c layout */
    case IK_F6: case IK_MEDIA_TOGGLE_PLAY_PAUSE: return EKEY_PLAY_PAUSE;
    case IK_F7:                          return EKEY_PTT;
    case IK_F8: case IK_CAMERA:          return EKEY_CAMERA;
    case IK_ASTERISK:                    return EKEY_STAR;
    case IK_SLASH: case IK_NUMBER_SIGN:  return EKEY_HASH;
    }
    return -1;
}

/* ---------------- TCP server (thread "ipc") ---------------- */
static int lsock = -1, csock = -1, bound_port, nclients;
static uint8_t held[0x200];           /* EL71 keys held by the current client */
static uint8_t *txbuf;                /* REDRAW packet */
#define REDRAW_HDR 21
#define FRAME_MIN_NS 33000000ull

int ipc_port(void) { return bound_port; }
int ipc_clients(void) { return __atomic_load_n(&nclients, __ATOMIC_RELAXED); }

static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static uint32_t get32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

static int send_all(const void *buf, size_t n)
{
    const uint8_t *p = buf;
    while (n) {
        ssize_t k = send(csock, p, n, MSG_NOSIGNAL);
        if (k < 0 && errno == EINTR) continue;
        if (k <= 0) return -1;
        p += k;
        n -= k;
    }
    return 0;
}

static void release_held(void)
{
    for (unsigned i = 0; i < sizeof held; i++)
        if (held[i]) { held[i] = 0; key_event(i, 0); }
}

static void drop_client(const char *why)
{
    if (csock < 0) return;
    LOGI("ipc", "client disconnected (%s)", why);
    close(csock);
    csock = -1;
    release_held();
}

static int send_redraw(rect_t r)
{
    static uint16_t fb[LCD_W * LCD_H];
    ipc_snapshot(fb);
    uint8_t *o = txbuf + REDRAW_HDR;
    for (int i = 0; i < LCD_W * LCD_H; i++) {
        uint16_t p = fb[i];
        uint8_t r5 = p >> 11, g6 = (p >> 5) & 63, b5 = p & 31;
        *o++ = (b5 << 3) | (b5 >> 2);
        *o++ = (g6 << 2) | (g6 >> 4);
        *o++ = (r5 << 3) | (r5 >> 2);
        *o++ = 0xFF;
    }
    if (r.x0 >= r.x1) r = (rect_t){ 0, 0, LCD_W, LCD_H };
    txbuf[0] = IPC_CMD_REDRAW;
    put32(txbuf + 1, REDRAW_HDR + LCD_W * LCD_H * 4);
    put32(txbuf + 5, r.x0);
    put32(txbuf + 9, r.y0);
    put32(txbuf + 13, r.x1 - 1);
    put32(txbuf + 17, r.y1 - 1);
    return send_all(txbuf, REDRAW_HDR + LCD_W * LCD_H * 4);
}

static void on_connect(int fd)
{
    if (csock >= 0) drop_client("replaced by a new connection");
    csock = fd;
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    __atomic_add_fetch(&nclients, 1, __ATOMIC_RELAXED);
    LOGI("ipc", "client connected");
    uint8_t scr[13] = { IPC_CMD_SCREEN };
    put32(scr + 1, sizeof scr);
    put32(scr + 5, LCD_W);
    put32(scr + 9, LCD_H);
    if (send_all(scr, sizeof scr) || send_redraw((rect_t){ 0, 0, LCD_W, LCD_H })) drop_client("send failed");
}

static void handle_packet(const uint8_t *p, uint32_t size)
{
    if (p[0] != IPC_CMD_KEY_EVENT) { LOGD("ipc", "ignoring packet cmd %d size %u", (int8_t)p[0], size); return; }
    if (size < 14) return;
    int state = (int8_t)p[5];
    uint32_t key = get32(p + 6), mods = get32(p + 10);
    int code = ipc_key_to_el71(key, mods);
    LOGD("ipc", "KEY_EVENT key %u state %d mods %x -> %03x", key, state, mods, code);
    if (code < 0) { if (log_once(0x49504300000000ull | key)) LOGW("ipc", "unmapped IPC key %u", key); return; }
    if (state == IPC_KEY_PRESS && !held[code]) { held[code] = 1; key_event(code, 1); }
    else if (state == IPC_KEY_RELEASE && held[code]) { held[code] = 0; key_event(code, 0); }
}

static void *ipc_thread(void *arg)
{
    (void)arg;
    static uint8_t rx[4096];
    size_t rxn = 0;
    bool pending = false;
    uint64_t last_tx = 0;
    for (;;) {
        struct pollfd fds[3] = { { lsock, POLLIN, 0 }, { frame_efd, POLLIN, 0 }, { csock, POLLIN, 0 } };
        int timeout = -1;
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        uint64_t now = (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
        if (pending && csock >= 0) {
            if (now - last_tx >= FRAME_MIN_NS) {
                pthread_mutex_lock(&snap_mu);
                rect_t r = ipc_dirty;
                ipc_dirty = (rect_t){ 0, 0, 0, 0 };
                pthread_mutex_unlock(&snap_mu);
                if (send_redraw(r)) drop_client("send failed");
                last_tx = now;
                pending = false;
            } else timeout = (int)((FRAME_MIN_NS - (now - last_tx)) / 1000000) + 1;
        }
        int n = poll(fds, csock >= 0 ? 3 : 2, timeout);
        if (n < 0) { if (errno == EINTR) continue; LOGE("ipc", "poll: %s", strerror(errno)); return NULL; }
        if (fds[0].revents & POLLIN) {
            int fd = accept4(lsock, NULL, NULL, SOCK_CLOEXEC);
            if (fd >= 0) { on_connect(fd); rxn = 0; pending = false; last_tx = now; }
        }
        if (fds[1].revents & POLLIN) {
            uint64_t v;
            if (read(frame_efd, &v, 8) == 8) pending = true;
        }
        if (csock >= 0 && (fds[2].revents & (POLLIN | POLLHUP | POLLERR))) {
            ssize_t k = recv(csock, rx + rxn, sizeof rx - rxn, 0);
            if (k <= 0) { if (k < 0 && errno == EINTR) continue; drop_client(k ? strerror(errno) : "EOF"); rxn = 0; continue; }
            rxn += k;
            size_t off = 0;
            while (rxn - off >= 5) {
                uint32_t sz = get32(rx + off + 1);
                if (sz < 5 || sz > sizeof rx) { drop_client("bad packet size"); rxn = off = 0; break; }
                if (rxn - off < sz) break;
                handle_packet(rx + off, sz);
                off += sz;
            }
            if (off) { memmove(rx, rx + off, rxn - off); rxn -= off; }
        }
    }
    return NULL;
}

static int ipc_listen(const char *addr)
{
    char host[256] = "127.0.0.1";
    const char *port = addr, *colon = strrchr(addr, ':');
    if (colon) {
        snprintf(host, sizeof host, "%.*s", (int)(colon - addr), addr);
        port = colon + 1;
    }
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(atoi(port)) };
    if (!*host || !strcmp(host, "*")) sa.sin_addr.s_addr = htonl(INADDR_ANY);
    else if (inet_pton(AF_INET, !strcmp(host, "localhost") ? "127.0.0.1" : host, &sa.sin_addr) != 1) {
        LOGE("ipc", "--ipc %s: need IPv4 HOST:PORT", addr);
        return -1;
    }
    lsock = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    int one = 1;
    setsockopt(lsock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (lsock < 0 || bind(lsock, (struct sockaddr *)&sa, sizeof sa) || listen(lsock, 1)) {
        LOGE("ipc", "--ipc %s: %s", addr, strerror(errno));
        if (lsock >= 0) close(lsock);
        lsock = -1;
        return -1;
    }
    socklen_t sl = sizeof sa;
    getsockname(lsock, (struct sockaddr *)&sa, &sl);
    bound_port = ntohs(sa.sin_port);
    return 0;
}

void ipc_init(const char *dir, const char *addr)
{
    static bool listener_added;
    if (!listener_added) { display_add_listener(snap_listener); listener_added = true; }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_exit_req;
    sa.sa_flags = SA_ONSTACK | SA_RESTART;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGUSR2, &sa, NULL);

    if (dir) {
        mkdir(dir, 0755);
        png_dir = dir;
        display_add_listener(on_frame);
        at_exit_hook(at_exit_png);
        LOGI("ipc", "PNG frames -> %s/last.png%s", dir, ipc_png_all ? " + frame-NNNNN.png" : "");
    }
    if (addr || ipc_scn_path) keypad_poll_start();
    if (addr && lsock < 0) {
        if (ipc_listen(addr)) die("ipc: cannot listen on %s", addr);
        frame_efd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
        txbuf = malloc(REDRAW_HDR + LCD_W * LCD_H * 4);
        if (ipc_spawn("ipc", ipc_thread, NULL)) die("ipc: cannot start thread");
        LOGI("ipc", "IpcProto server on %s (port %d)", addr, bound_port);
    }
    if (ipc_scn_path) {
        const char *shots = dir ? dir : "scn-out";
        mkdir(shots, 0755);
        scn_start(ipc_scn_path, shots);
    }
}
