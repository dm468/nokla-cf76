/* dev/rsvc_ovl.c — runner services 0x700: the game overlay (rsvc_proto.h): Xbox-button trigger, frozen frame,
 * screenshots (PNG), screen recording (AVI: MJPEG 240x320 at 20 fps + PCM 24 kHz stereo of the EL71 mix), the
 * runner's master volume, overlay info, the files waiting for the memory card (PEND: the overlay copies them
 * onto 4:\\ through the firmware's own file system, so its FAT cache stays right).
 *
 * Threads: ops and the Xbox hook (input.h EKEY_XBOX, and EKEY_MENU_OVL = the Nokia Menu key while a daemon polls;
 * delivered by input_poll) run on thread F; the recorder is a
 * thread of its own ("ovl-rec": frames from ipc_snapshot(), encoder src/jpeg_enc.c, file writes); the sound tap
 * runs on thread "snd" (an SPSC ring to the recorder).  Nothing but the hook pointer exists before the first
 * call; the recorder thread exists only while recording.
 * Env: EL71_OVL_DIR (folder, see rsvc_proto.h), EL71_REC_FPS (1..30, default 20), EL71_REC_Q (JPEG quality,
 * default 75), EL71_REC_MINFREE_MB (refuse / stop below; default 200 / 100), EL71_RSVC_OVL=0 (off). */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sched.h>
#include <signal.h>
#include <sys/mount.h>
#include <sys/ioctl.h>
#include <sys/sysmacros.h>
#include <linux/fs.h>
#include <linux/loop.h>
#include <sys/wait.h>
#include "btpad.h"
#include "display.h"
#include "input.h"
#include "ipc.h"
#include "jpeg_enc.h"
#include "log.h"
#include "mmc.h"
#include "mmc_fs.h"
#include "rsvc.h"
#include "snd.h"
#include "sublcd.h"
#include "timers.h"

#define ALIVE_NS   5000000000ull        /* a daemon that polled within 5 s gets the presses */
#define GRAB_NS    3000000000ull
#define AUD_RATE   24000u
#define AUD_RING   (1u << 15)           /* stereo frames, 1.36 s */
#define MEDIA_ROOT "/data/media/0"      /* KaiOS internal storage (= /sdcard) */
#define MEDIA_UID  1023                 /* media_rw */

static uint64_t mono_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

/* ---------------------------------------------------------------- state (thread F) */
static struct {
    bool listener;
    uint64_t last_poll;
    uint32_t pending, presses;
    bool grab;
    htimer_t *grab_tmr, *restore_tmr;
    uint32_t frames_at_close;
    uint16_t frozen[LCD_W * LCD_H];
    bool have_frozen;
    uint32_t fps_x10;
    uint64_t ft[256];                   /* panel frame times (ring) */
    unsigned ft_n;
    char dir[200];
    char last_shot[320];
    int vol_db;                         /* 0 .. -45, -99 mute */
} ov;

static bool ovl_off;

/* panel frames (thread F): for the fps of whatever runs */
static void on_frame(const display_t *d, rect_t dirty)
{
    (void)d; (void)dirty;
    ov.ft[ov.ft_n++ % 256] = mono_ns();
}

static uint32_t fps_now_x10(void)
{
    uint64_t now = mono_ns();
    unsigned n = 0;
    for (unsigned i = 0; i < 256 && i < ov.ft_n; i++)
        if (now - ov.ft[(ov.ft_n - 1 - i) % 256] <= 2000000000ull) n++;
        else break;
    return n * 5;                       /* frames in 2 s -> frames/s x10 */
}

/* overlay closed: an application that does not redraw when it gets the screen back (a Java MIDlet with a still
 * screen: seen with Bejeweled, 2026-12-10) would leave the overlay's pixels on the panel.  If nothing drew a frame
 * 250 ms after the close, the frame of the press (= that application's screen) goes back on the panel. */
static void restore_proc(void *o)
{
    (void)o;
    display_t *d = display_get();
    if (ov.grab || !ov.have_frozen || d->frames != ov.frames_at_close || rsvc_present_state() == 1) return;
    for (int y = 0; y < LCD_H; y++) memcpy(d->pix + y * d->stride, ov.frozen + y * LCD_W, LCD_W * 2);
    display_mark_dirty(0, 0, LCD_W, LCD_H);
    display_frame_done();
    LOGI("ovl", "nothing redrew the screen after the overlay closed: the frame of the press restored");
}

static void grab_set(bool on)
{
    if (on == ov.grab) return;
    ov.grab = on;
    if (btpad_enabled()) btpad_keys_force(on);
    if (!on && ov.restore_tmr) {
        ov.frames_at_close = display_get()->frames;
        htimer_mod_in(ov.restore_tmr, 250000000ull);
    }
    LOGI("ovl", "overlay %s", on ? "open (pad keys to the overlay, games see an idle pad)" : "closed");
}

static void grab_expire(void *o)
{
    (void)o;
    if (ov.grab) { LOGW("ovl", "overlay daemon stopped polling: grab released"); grab_set(false); }
}

bool rsvc_ovl_grabbed(void) { return ov.grab; }

/* input.h alive hook (thread F): a daemon polled within 5 s -> the Nokia Menu key (EKEY_MENU_OVL) is the trigger */
static int daemon_alive(void)
{
    uint64_t now = mono_ns();
    return ov.last_poll && now - ov.last_poll <= ALIVE_NS;
}

/* input.h hook (thread F): the Xbox button (and the Nokia Menu key while a daemon polls) */
static void xbox(int down)
{
    if (!down) return;
    ov.presses++;
    uint64_t now = mono_ns();
    if (!ov.last_poll || now - ov.last_poll > ALIVE_NS) {
        if (log_once(0x4F564C0000000001ull)) LOGI("ovl", "Xbox button: no overlay daemon polling (nothing to do)");
        return;
    }
    if (!ov.grab) {                     /* opening: freeze what the panel shows now, before the overlay draws */
        ipc_snapshot(ov.frozen);
        ov.have_frozen = true;
        ov.fps_x10 = fps_now_x10();
    }
    ov.pending++;
    LOGI("ovl", "Xbox button (%s), fps before %.1f", ov.grab ? "close" : "open", ov.fps_x10 / 10.0);
}

/* ---------------------------------------------------------------- files */
static const char *base_dir(void)
{
    if (ov.dir[0]) return ov.dir;
    const char *e = getenv("EL71_OVL_DIR");
    struct stat st;
    if (e && *e) snprintf(ov.dir, sizeof ov.dir, "%s", e);
    else if (!stat(MEDIA_ROOT, &st) && S_ISDIR(st.st_mode)) snprintf(ov.dir, sizeof ov.dir, "%s/EL71", MEDIA_ROOT);
    else {
        e = getenv("EL71_ELFDATA");
        if (e && *e) snprintf(ov.dir, sizeof ov.dir, "%s/EL71", e);
        else if (mmc_opt_path && strrchr(mmc_opt_path, '/'))
            snprintf(ov.dir, sizeof ov.dir, "%.*selfdata/EL71", (int)(strrchr(mmc_opt_path, '/') - mmc_opt_path + 1), mmc_opt_path);
        else snprintf(ov.dir, sizeof ov.dir, "elfdata/EL71");
    }
    return ov.dir;
}

static void own(const char *path)
{
    if (geteuid() == 0 && !strncmp(path, MEDIA_ROOT "/", sizeof MEDIA_ROOT)) {
        if (chown(path, MEDIA_UID, MEDIA_UID)) { /* not fatal */ }
    }
}

static int mkdirs(const char *p)
{
    char b[320];
    snprintf(b, sizeof b, "%s", p);
    for (char *s = b + 1; *s; s++)
        if (*s == '/') {
            *s = 0;
            if (mkdir(b, 0775)) { if (errno != EEXIST) return -errno; }
            else own(b);
            *s = '/';
        }
    if (mkdir(b, 0775) && errno != EEXIST) return -errno;
    own(b);
    return 0;
}

/* DIR/SUB/EL71_YYYYMMDD_HHMMSS[_N].EXT, created exclusively; returns fd or -errno, name in out */
static int new_file(const char *sub, const char *ext, char *out, unsigned outsz, char *name, unsigned namesz)
{
    char d[256];
    snprintf(d, sizeof d, "%s/%s", base_dir(), sub);
    int r = mkdirs(d);
    if (r) { LOGW("ovl", "cannot create %s: %s", d, strerror(-r)); return r; }
    /* local time as the EL71 shows it (its own zone: the Nokia kernel clock is UTC, KaiOS has no zone); TZ wins */
    time_t t = time(NULL);
    struct tm lt;
    int sh;
    const char *tz = getenv("TZ");
    if ((!tz || !*tz) && fw_tz_shift(t, &sh) == 0) { time_t l = t + (time_t)sh * 60; gmtime_r(&l, &lt); }
    else localtime_r(&t, &lt);
    char stamp[32];
    strftime(stamp, sizeof stamp, "EL71_%Y%m%d_%H%M%S", &lt);
    for (int i = 1; i < 100; i++) {
        if (i == 1) snprintf(name, namesz, "%s.%s", stamp, ext);
        else snprintf(name, namesz, "%s_%d.%s", stamp, i, ext);
        snprintf(out, outsz, "%s/%s", d, name);
        int fd = open(out, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0664);
        if (fd >= 0) { own(out); return fd; }
        if (errno != EEXIST) return -errno;
    }
    return -RSVC_EEXIST;
}

static uint32_t free_mb(const char *p)
{
    struct statvfs v;
    if (statvfs(p, &v)) return 0;
    return (uint32_t)((uint64_t)v.f_bavail * v.f_frsize >> 20);
}

static uint32_t env_u(const char *n, uint32_t def, uint32_t lo, uint32_t hi)
{
    const char *e = getenv(n);
    if (!e || !*e) return def;
    long v = atol(e);
    return v < (long)lo ? lo : v > (long)hi ? hi : (uint32_t)v;
}

static int32_t put_file_info(uint32_t a, const char *name, uint32_t bytes)
{
    if (!a) return 0;
    if (!rsvc_rd(a, 4)) return -RSVC_EFAULT;
    uint32_t size = *(volatile uint32_t *)(uintptr_t)a;
    if (size > sizeof(rsvc_ovl_file_t)) size = sizeof(rsvc_ovl_file_t);
    if (size < 8 || !rsvc_wr(a, size)) return -RSVC_EFAULT;
    rsvc_ovl_file_t v;
    memset(&v, 0, sizeof v);
    v.size = sizeof v;
    v.bytes = bytes;
    snprintf(v.name, sizeof v.name, "%s", name);
    snprintf(v.dir, sizeof v.dir, "%s", base_dir());
    memcpy((void *)(uintptr_t)a, &v, size);
    return 0;
}

/* ---------------------------------------------------------------- screenshot */
static int32_t shot(uint32_t a, uint32_t flags)
{
    static uint16_t now[LCD_W * LCD_H];
    const uint16_t *pix = ov.frozen;
    if (flags == RSVC_SHOT_NOW || !ov.have_frozen) { ipc_snapshot(now); pix = now; }
    else if (flags != RSVC_SHOT_FROZEN) return -RSVC_EINVAL;
    char path[320], name[48];
    int fd = new_file("Screenshots", "png", path, sizeof path, name, sizeof name);
    if (fd < 0) return fd;
    close(fd);
    if (free_mb(path) < 8) { unlink(path); return -RSVC_ENOSPC; }
    uint64_t t0 = mono_ns();
    if (png_write_rgb565(path, pix, LCD_W, LCD_H, LCD_W)) { unlink(path); LOGW("ovl", "screenshot %s: write failed", path); return -RSVC_EIO; }
    struct stat st;
    uint32_t bytes = stat(path, &st) ? 0 : (uint32_t)st.st_size;
    snprintf(ov.last_shot, sizeof ov.last_shot, "%s", path);
    LOGI("ovl", "screenshot (%s frame) -> %s, %u bytes, %.1f ms", pix == ov.frozen ? "frozen" : "current", path, bytes,
         (mono_ns() - t0) / 1e6);
    return put_file_info(a, name, bytes);
}

static int32_t shot_read(uint32_t buf, uint32_t len, uint32_t off)
{
    if (!ov.last_shot[0]) return -RSVC_ENOENT;
    if (len > 65536) len = 65536;
    if (!rsvc_wr(buf, len)) return -RSVC_EFAULT;
    int fd = open(ov.last_shot, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -RSVC_ENOENT;
    ssize_t n = pread(fd, (void *)(uintptr_t)buf, len, off);
    close(fd);
    return n < 0 ? -RSVC_EIO : (int32_t)n;
}

/* ---------------------------------------------------------------- volume */
static int32_t volume(int32_t steps)
{
    int v = ov.vol_db;
    for (; steps > 0; steps--) v = v <= -99 ? -45 : v + 3 > 0 ? 0 : v + 3;
    for (; steps < 0; steps++) v = v <= -45 ? -99 : v - 3;
    if (v != ov.vol_db) {
        ov.vol_db = v;
        int g = v <= -99 ? 0 : (int)(32768.0 * pow(10.0, v / 20.0) + 0.5);
        snd_set_master_q15(g);
        LOGI("ovl", "master volume %d dB%s", v <= -99 ? 0 : v, v <= -99 ? " (mute)" : "");
    }
    return v;
}

/* ---------------------------------------------------------------- recorder */
typedef struct { char id[4]; uint32_t flags, off, size; } avi_idx_t;

static struct {
    volatile int on;                    /* 1 recording (thread running) */
    volatile int stop;
    volatile uint32_t frames, ms, kb;
    uint32_t limit_s, fps, quality;
    int32_t end;
    int fd;
    char path[320], name[48];
    avi_idx_t *idx;
    size_t nidx, cap;
    uint32_t pos, movi, max_v, max_a;
    uint64_t aframes;
    /* audio ring (thread snd -> recorder) */
    int16_t ring[AUD_RING * 2];
    volatile uint32_t w, r;
} rc;

int rsvc_ovl_rec_active(void) { return rc.on; }

static void tap(const int16_t *buf, unsigned frames)     /* thread snd: 48 kHz stereo -> 24 kHz stereo */
{
    if (!rc.on) return;
    uint32_t w = rc.w, r = __atomic_load_n(&rc.r, __ATOMIC_ACQUIRE);
    for (unsigned i = 0; i + 1 < frames; i += 2) {
        if (w - r >= AUD_RING) break;   /* recorder behind: drop */
        int16_t *o = &rc.ring[(w % AUD_RING) * 2];
        o[0] = (int16_t)((buf[2 * i] + buf[2 * i + 2]) >> 1);
        o[1] = (int16_t)((buf[2 * i + 1] + buf[2 * i + 3]) >> 1);
        w++;
    }
    __atomic_store_n(&rc.w, w, __ATOMIC_RELEASE);
}

static void le16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void le32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

#define AVI_HDR 326u                    /* bytes before the first movi chunk (the movi fourcc is at 322) */

static void avi_header(uint8_t *h, uint32_t file_size, uint32_t movi_size, uint32_t frames, uint64_t aframes, uint32_t fps)
{
    memset(h, 0, AVI_HDR);
    uint8_t *p = h;
#define FCC(s) (memcpy(p, s, 4), p += 4)
#define U32(v) (le32(p, (uint32_t)(v)), p += 4)
#define U16(v) (le16(p, (uint32_t)(v)), p += 2)
    FCC("RIFF"); U32(file_size - 8); FCC("AVI ");
    FCC("LIST"); U32(294); FCC("hdrl");
    FCC("avih"); U32(56);
    U32(1000000u / fps); U32(1000000); U32(0); U32(0x110); U32(frames); U32(0); U32(2); U32(rc.max_v + 8);
    U32(LCD_W); U32(LCD_H); U32(0); U32(0); U32(0); U32(0);
    FCC("LIST"); U32(4 + 64 + 48); FCC("strl");
    FCC("strh"); U32(56); FCC("vids"); FCC("MJPG"); U32(0); U16(0); U16(0); U32(0); U32(1); U32(fps); U32(0);
    U32(frames); U32(rc.max_v); U32(0xFFFFFFFFu); U32(0); U16(0); U16(0); U16(LCD_W); U16(LCD_H);
    FCC("strf"); U32(40); U32(40); U32(LCD_W); U32(LCD_H); U16(1); U16(24); FCC("MJPG"); U32(LCD_W * LCD_H * 3);
    U32(0); U32(0); U32(0); U32(0);
    FCC("LIST"); U32(4 + 64 + 26); FCC("strl");
    FCC("strh"); U32(56); FCC("auds"); U32(0); U32(0); U16(0); U16(0); U32(0); U32(1); U32(AUD_RATE); U32(0);
    U32((uint32_t)aframes); U32(rc.max_a); U32(0xFFFFFFFFu); U32(4); U16(0); U16(0); U16(0); U16(0);
    FCC("strf"); U32(18); U16(1); U16(2); U32(AUD_RATE); U32(AUD_RATE * 4); U16(4); U16(16); U16(0);
    FCC("LIST"); U32(movi_size); FCC("movi");
    if (p - h != (long)AVI_HDR) LOGE("ovl", "AVI header layout: %ld bytes", (long)(p - h));
#undef FCC
#undef U32
#undef U16
}

static int wr_all(int fd, const void *b, size_t n)
{
    const uint8_t *p = b;
    while (n) {
        ssize_t k = write(fd, p, n);
        if (k < 0) { if (errno == EINTR) continue; return -errno; }
        p += k, n -= (size_t)k;
    }
    return 0;
}

static int chunk(const char *id, const void *data, uint32_t n)
{
    uint8_t h[8];
    memcpy(h, id, 4);
    le32(h + 4, n);
    int r = wr_all(rc.fd, h, 8);
    if (!r && n) r = wr_all(rc.fd, data, n);
    static const uint8_t pad = 0;
    if (!r && (n & 1)) r = wr_all(rc.fd, &pad, 1);
    if (r) return r;
    if (rc.nidx == rc.cap) {
        size_t c = rc.cap ? rc.cap * 2 : 4096;
        avi_idx_t *x = realloc(rc.idx, c * sizeof *x);
        if (!x) return -ENOMEM;
        rc.idx = x, rc.cap = c;
    }
    avi_idx_t *e = &rc.idx[rc.nidx++];
    memcpy(e->id, id, 4);
    e->flags = id[2] == 'd' ? 0x10 : 0;
    e->off = rc.pos - (AVI_HDR - 4);    /* relative to the 'movi' fourcc */
    e->size = n;
    rc.pos += 8 + n + (n & 1);
    return 0;
}

static void header_now(void)
{
    uint8_t h[AVI_HDR];
    avi_header(h, rc.pos, rc.pos - (AVI_HDR - 4), rc.frames, rc.aframes, rc.fps);
    if (pwrite(rc.fd, h, AVI_HDR, 0) != (ssize_t)AVI_HDR) { /* reported by the next write */ }
}

static void *rec_thread(void *arg)
{
    (void)arg;
    if (nice(10) < 0) { /* best effort */ }
    static uint16_t frame[LCD_W * LCD_H];
    size_t cap = jpeg_enc_bound(LCD_W, LCD_H);
    uint8_t *jpg = malloc(cap);
    int16_t *aud = malloc(AUD_RING * 4);
    uint32_t jn = 0;
    int err = 0;
    const uint64_t period = 1000000000ull / rc.fps, per_tick = AUD_RATE / rc.fps;
    const uint32_t stop_mb = env_u("EL71_REC_MINFREE_MB", 200, 0, 100000) / 2;
    uint64_t t0 = mono_ns(), cost = 0, enc_max = 0;
    uint32_t dups = 0;
    if (!jpg || !aud) err = -ENOMEM;
    for (uint64_t k = 0; !err; k++) {
        uint64_t due = t0 + k * period;
        struct timespec ts = { (time_t)(due / 1000000000ull), (long)(due % 1000000000ull) };
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) { }
        if (rc.stop) break;
        uint64_t now = mono_ns();
        if ((now - t0) / 1000000ull >= (uint64_t)rc.limit_s * 1000u) { rc.end = -RSVC_ETIMEDOUT; break; }
        if (k % (rc.fps * 2) == 0 && free_mb(rc.path) < stop_mb) { rc.end = -RSVC_ENOSPC; break; }
        if (k && now >= due + period) { dups++; }        /* late: this tick repeats the last frame */
        else {
            ipc_snapshot(frame);
            uint64_t a = mono_ns();
            jn = (uint32_t)jpeg_enc_rgb565(frame, LCD_W, LCD_H, LCD_W, (int)rc.quality, jpg, cap);
            uint64_t d = mono_ns() - a;
            cost += d;
            if (d > enc_max) enc_max = d;
            if (!jn) { err = -EIO; break; }
        }
        if (jn > rc.max_v) rc.max_v = jn;
        if ((err = chunk("00dc", jpg, jn))) break;
        rc.frames++;
        /* sound: what the mixer produced since the last tick, kept within [target, target + 200 ms] of the video
         * timeline (target = 100 ms behind it: the mixer delivers 20 ms periods just in time); silence while EL71
         * plays nothing (the mixer sleeps then) */
        int64_t target = (int64_t)((k + 1) * per_tick) - (int64_t)(AUD_RATE / 10);
        uint32_t w = __atomic_load_n(&rc.w, __ATOMIC_ACQUIRE), r = rc.r, avail = w - r;
        if ((int64_t)(rc.aframes + avail) > target + (int64_t)(AUD_RATE / 5)) {
            int64_t skip = (int64_t)(rc.aframes + avail) - (target + AUD_RATE / 10);
            if (skip > avail) skip = avail;
            r += (uint32_t)skip, avail -= (uint32_t)skip;
        }
        uint32_t n = 0;
        for (; n < avail; n++, r++) { const int16_t *s = &rc.ring[(r % AUD_RING) * 2]; aud[2 * n] = s[0]; aud[2 * n + 1] = s[1]; }
        __atomic_store_n(&rc.r, r, __ATOMIC_RELEASE);
        if ((int64_t)(rc.aframes + n) < target) {
            uint32_t pad = (uint32_t)(target - (int64_t)(rc.aframes + n));
            if (n + pad > AUD_RING) pad = AUD_RING - n;
            memset(aud + 2 * n, 0, (size_t)pad * 4);
            n += pad;
        }
        if (n) {
            if (n * 4 > rc.max_a) rc.max_a = n * 4;
            if ((err = chunk("01wb", aud, n * 4))) break;
            rc.aframes += n;
        }
        rc.ms = (uint32_t)((k + 1) * 1000u / rc.fps);
        rc.kb = rc.pos >> 10;
        if (k % rc.fps == rc.fps - 1) header_now();       /* a readable file at any time (power loss, kill) */
        if (rc.pos > 0x7F000000u) { rc.end = -RSVC_ENOSPC; break; }   /* AVI 1.0: 2 GB */
    }
    if (err) rc.end = -RSVC_EIO, LOGW("ovl", "recording: write error %s", strerror(-err));
    /* index + final header */
    uint8_t h[8];
    memcpy(h, "idx1", 4);
    le32(h + 4, (uint32_t)(rc.nidx * 16));
    if (wr_all(rc.fd, h, 8) == 0)
        for (size_t i = 0; i < rc.nidx; i++) {
            uint8_t e[16];
            memcpy(e, rc.idx[i].id, 4);
            le32(e + 4, rc.idx[i].flags); le32(e + 8, rc.idx[i].off); le32(e + 12, rc.idx[i].size);
            if (wr_all(rc.fd, e, 16)) break;
        }
    uint32_t movi_end = rc.pos;
    rc.pos += 8 + (uint32_t)rc.nidx * 16;
    uint8_t hd[AVI_HDR];
    avi_header(hd, rc.pos, movi_end - (AVI_HDR - 4), rc.frames, rc.aframes, rc.fps);
    if (pwrite(rc.fd, hd, AVI_HDR, 0) != (ssize_t)AVI_HDR) rc.end = -RSVC_EIO;
    close(rc.fd);
    rc.fd = -1;
    rc.kb = rc.pos >> 10;
    LOGI("ovl", "recording %s: %u frames (%u repeated: encoder late) = %.1f s, sound %.1f s, %u KB, JPEG %.1f ms avg / %.1f ms max (%s)",
         rc.path, rc.frames, dups, rc.frames / (double)rc.fps, rc.aframes / (double)AUD_RATE, rc.kb,
         rc.frames > dups ? cost / 1e6 / (rc.frames - dups) : 0.0, enc_max / 1e6,
         rc.end == 0 ? "stopped" : rc.end == -RSVC_ETIMEDOUT ? "time limit" : rc.end == -RSVC_ENOSPC ? "disk space" : "error");
    free(jpg);
    free(aud);
    free(rc.idx);
    rc.idx = NULL, rc.nidx = rc.cap = 0;
    snd_set_tap(NULL);
    __atomic_store_n(&rc.on, 0, __ATOMIC_RELEASE);
    return NULL;
}

static void rec_wait_end(int ms)
{
    for (int i = 0; i < ms && rc.on; i++) {
        struct timespec t = { 0, 1000000 };
        nanosleep(&t, NULL);
    }
}

static int32_t rec(uint32_t on, uint32_t limit, uint32_t a)
{
    if (!on) {
        if (!rc.on) return 0;
        rc.end = 0;
        rc.stop = 1;
        rec_wait_end(2000);                 /* the thread finishes its frame + writes the index (a few ms) */
        return put_file_info(a, rc.name, rc.kb << 10);
    }
    if (rc.on) return -RSVC_EALREADY;
    char vd[256];
    snprintf(vd, sizeof vd, "%s/Videos", base_dir());
    int r = mkdirs(vd);
    if (r) return r;
    uint32_t need = env_u("EL71_REC_MINFREE_MB", 200, 0, 100000), fr = free_mb(vd);
    if (fr < need) { LOGW("ovl", "recording refused: %u MB free in %s (< %u MB)", fr, vd, need); return -RSVC_ENOSPC; }
    int fd = new_file("Videos", "avi", rc.path, sizeof rc.path, rc.name, sizeof rc.name);
    if (fd < 0) return fd;
    rc.fd = fd;
    rc.fps = env_u("EL71_REC_FPS", 20, 1, 30);
    rc.quality = env_u("EL71_REC_Q", 75, 10, 95);
    rc.limit_s = limit ? (limit > 3600 ? 3600 : limit) : 600;
    rc.frames = rc.ms = rc.kb = 0;
    rc.aframes = 0;
    rc.max_v = rc.max_a = 0;
    rc.end = 0;
    rc.stop = 0;
    rc.pos = AVI_HDR;
    uint8_t h[AVI_HDR];
    avi_header(h, AVI_HDR, 4, 0, 0, rc.fps);
    if (wr_all(fd, h, AVI_HDR)) { close(fd); unlink(rc.path); return -RSVC_EIO; }
    rc.w = rc.r = 0;
    rc.on = 1;
    snd_set_tap(tap);
    if (ipc_spawn("ovl-rec", rec_thread, NULL)) {
        rc.on = 0;
        snd_set_tap(NULL);
        close(fd);
        unlink(rc.path);
        return -RSVC_ENOMEM;
    }
    LOGI("ovl", "recording -> %s (MJPEG %ux%u %u fps q%u + PCM %u Hz stereo, limit %u s, %u MB free)", rc.path, LCD_W,
         LCD_H, rc.fps, rc.quality, AUD_RATE, rc.limit_s, fr);
    return put_file_info(a, rc.name, AVI_HDR);
}

/* ---------------------------------------------------------------- info / frame */
static uint32_t mem_avail_kb(void)
{
    FILE *f = fopen("/proc/meminfo", "r");
    if (!f) return 0;
    char l[128];
    unsigned long v = 0;
    while (fgets(l, sizeof l, f))
        if (sscanf(l, "MemAvailable: %lu", &v) == 1) break;
    fclose(f);
    return (uint32_t)v;
}

/* files waiting in DIR/SUB with this extension (case-insensitive) */
static uint32_t count_files(const char *sub, const char *ext)
{
    char d[256];
    snprintf(d, sizeof d, "%s/%s", base_dir(), sub);
    DIR *dir = opendir(d);
    if (!dir) return 0;
    uint32_t n = 0;
    size_t el = strlen(ext);
    struct dirent *e;
    while ((e = readdir(dir))) {
        size_t l = strlen(e->d_name);
        if (e->d_name[0] != '.' && l > el && !strcasecmp(e->d_name + l - el, ext)) n++;
    }
    closedir(dir);
    return n;
}

/* ---------------------------------------------------------------- files waiting for the card (PEND*) */
static const char *pend_sub(uint32_t kind) { return kind == RSVC_PEND_SHOT ? "Screenshots" : "Videos"; }
static const char *pend_ext(uint32_t kind) { return kind == RSVC_PEND_SHOT ? ".png" : ".avi"; }

/* a name the overlay may ask for: one of our files, no path */
static bool pend_name_ok(uint32_t kind, const char *n)
{
    size_t l = strlen(n);
    return kind <= RSVC_PEND_VIDEO && l > 4 && l < 48 && n[0] != '.' && !strchr(n, '/') &&
           !strcasecmp(n + l - 4, pend_ext(kind));
}

static bool is_recording(uint32_t kind, const char *name)
{
    if (!rc.on || kind != RSVC_PEND_VIDEO) return false;
    const char *b = strrchr(rc.path, '/');
    return b && !strcmp(b + 1, name);
}

static int cmp_str(const void *a, const void *b) { return strcmp(*(char *const *)a, *(char *const *)b); }

/* the index-th waiting file (sorted: shots, then videos, by name); returns the count */
static uint32_t pend_find(uint32_t index, uint32_t *kind, char *name, uint32_t *bytes)
{
    uint32_t total = 0;
    for (uint32_t k = RSVC_PEND_SHOT; k <= RSVC_PEND_VIDEO; k++) {
        char d[256];
        snprintf(d, sizeof d, "%s/%s", base_dir(), pend_sub(k));
        DIR *dir = opendir(d);
        if (!dir) continue;
        char *names[512];
        unsigned n = 0;
        struct dirent *e;
        while ((e = readdir(dir)) && n < 512)
            if (pend_name_ok(k, e->d_name) && !is_recording(k, e->d_name)) names[n++] = strdup(e->d_name);
        closedir(dir);
        qsort(names, n, sizeof names[0], cmp_str);
        for (unsigned i = 0; i < n; i++) {
            if (total == index && name) {
                *kind = k;
                snprintf(name, 48, "%s", names[i]);
                char p[320];
                struct stat sb;
                snprintf(p, sizeof p, "%s/%s", d, names[i]);
                *bytes = stat(p, &sb) ? 0 : (uint32_t)sb.st_size;
            }
            total++;
            free(names[i]);
        }
    }
    return total;
}

static int32_t pend_get(uint32_t a, rsvc_ovl_pend_t *v)
{
    if (!rsvc_rd(a, 4)) return -RSVC_EFAULT;
    uint32_t size = *(volatile uint32_t *)(uintptr_t)a;
    if (size < sizeof *v || !rsvc_rd(a, sizeof *v)) return -RSVC_EFAULT;
    memcpy(v, (void *)(uintptr_t)a, sizeof *v);
    v->name[sizeof v->name - 1] = 0;
    return pend_name_ok(v->kind, v->name) ? 0 : -RSVC_EINVAL;
}

static int32_t pend_list(uint32_t index, uint32_t a)
{
    rsvc_ovl_pend_t v;
    memset(&v, 0, sizeof v);
    uint32_t n = pend_find(index, &v.kind, v.name, &v.bytes);
    if (a && index < n) {
        if (!rsvc_rd(a, 4)) return -RSVC_EFAULT;
        uint32_t size = *(volatile uint32_t *)(uintptr_t)a;
        if (size > sizeof v) size = sizeof v;
        if (size < 8 || !rsvc_wr(a, size)) return -RSVC_EFAULT;
        v.size = sizeof v;
        memcpy((void *)(uintptr_t)a, &v, size);
    }
    return (int32_t)n;
}

static int32_t pend_read(uint32_t a, uint32_t buf, uint32_t len)
{
    rsvc_ovl_pend_t v;
    int32_t r = pend_get(a, &v);
    if (r) return r;
    if (len > 65536) len = 65536;
    if (!rsvc_wr(buf, len)) return -RSVC_EFAULT;
    char p[320];
    snprintf(p, sizeof p, "%s/%s/%s", base_dir(), pend_sub(v.kind), v.name);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -RSVC_ENOENT;
    ssize_t n = pread(fd, (void *)(uintptr_t)buf, len, v.off);
    close(fd);
    return n < 0 ? -RSVC_EIO : (int32_t)n;
}

static int32_t pend_done(uint32_t a)
{
    rsvc_ovl_pend_t v;
    int32_t r = pend_get(a, &v);
    if (r) return r;
    if (is_recording(v.kind, v.name)) return -RSVC_EBUSY;
    char p[320];
    snprintf(p, sizeof p, "%s/%s/%s", base_dir(), pend_sub(v.kind), v.name);
    struct stat sb;
    if (stat(p, &sb)) return -RSVC_ENOENT;
    if ((uint64_t)sb.st_size != v.bytes) {
        LOGW("ovl", "%s: %u bytes on the card, %llu here: kept", p, v.bytes, (unsigned long long)sb.st_size);
        return -RSVC_EINVAL;
    }
    if (unlink(p)) return -RSVC_EIO;
    LOGI("ovl", "%s copied onto 4:\\ by the overlay (%u bytes): deleted here", p, v.bytes);
    return 0;
}

/* CARD_WRITE: the waiting files straight onto the raw microSD (thread F: the firmware is stopped, it cannot touch
 * the card meanwhile).  The device is closed (mmc_suspend), a child process mounts the FAT partition with the kernel's
 * vfat in a mount namespace of its own (gone with the child: a crash or kill never leaves the card mounted), copies,
 * syncs, unmounts and reports through a pipe; then the device is opened again.  Nokia copies are deleted only for
 * files the child reported written with the right size after a clean unmount. */
#define CW_MAX 256
#define CW_MNT "/data/local/tmp/el71-cardw"
static int cw_tz_min;                   /* EL71's zone (minutes east of UTC) for the vfat mount */
static void cw_put(int fd, const char *s) { if (write(fd, s, strlen(s)) < 0) { /* parent sees a short report */ } }

/* the FAT partition of a raw disk (card image file or a block device without partition nodes): its first MBR entry
 * (or the whole disk when sector 0 is a FAT boot sector itself) */
int mmc_part_find(const char *dev, uint64_t *off, uint64_t *size)
{
    uint8_t s0[512];
    int fd = open(dev, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -errno;
    ssize_t k = pread(fd, s0, 512, 0);
    struct stat sb;
    uint64_t total = 0;
    if (!fstat(fd, &sb)) total = S_ISBLK(sb.st_mode) ? 0 : (uint64_t)sb.st_size;
    if (!total) { uint64_t b = 0; if (!ioctl(fd, BLKGETSIZE64, &b)) total = b; }
    close(fd);
    if (k != 512 || s0[510] != 0x55 || s0[511] != 0xAA) return -EINVAL;
    const uint8_t *pe = s0 + 446;
    uint32_t st = pe[8] | pe[9] << 8 | pe[10] << 16 | (uint32_t)pe[11] << 24;
    uint32_t ns = pe[12] | pe[13] << 8 | pe[14] << 16 | (uint32_t)pe[15] << 24;
    uint8_t t = pe[4];
    if ((t == 0x01 || t == 0x04 || t == 0x06 || t == 0x0B || t == 0x0C || t == 0x0E) && st && ns &&
        ((uint64_t)st + ns) * 512 <= total) {
        *off = (uint64_t)st * 512;
        *size = (uint64_t)ns * 512;
        return 0;
    }
    if (!memcmp(s0 + 54, "FAT", 3) || !memcmp(s0 + 82, "FAT32", 5)) { *off = 0; *size = total; return 0; }
    return -EINVAL;
}

/* a loop device over DEV at OFF (child only; auto-cleared at the umount).  Node made in /dev (tmpfs). */
int mmc_loop_attach(const char *dev, uint64_t off, uint64_t size, char *node, unsigned n, int *lfd_out)
{
    int c = open("/dev/loop-control", O_RDWR | O_CLOEXEC);
    if (c < 0) return -errno;
    int nr = ioctl(c, LOOP_CTL_GET_FREE);
    close(c);
    if (nr < 0) return -errno;
    snprintf(node, n, "/dev/el71-cardw-loop%d", nr);
    unlink(node);
    if (mknod(node, S_IFBLK | 0600, makedev(7, nr))) return -errno;
    int lfd = open(node, O_RDWR | O_CLOEXEC), ffd = open(dev, O_RDWR | O_CLOEXEC);
    int e = 0;
    if (lfd < 0 || ffd < 0 || ioctl(lfd, LOOP_SET_FD, ffd)) e = -errno;
    if (ffd >= 0) close(ffd);
    if (!e) {
        struct loop_info64 li;
        memset(&li, 0, sizeof li);
        li.lo_offset = off;
        li.lo_sizelimit = size;
        li.lo_flags = LO_FLAGS_AUTOCLEAR;
        if (ioctl(lfd, LOOP_SET_STATUS64, &li)) { e = -errno; ioctl(lfd, LOOP_CLR_FD, 0); }
    }
    if (e) { if (lfd >= 0) close(lfd); unlink(node); return e; }
    *lfd_out = lfd;
    return 0;
}

static void cw_child(int out, const char *dev, uint32_t n, const uint32_t *kind, char (*name)[48], const uint32_t *bytes)
{
    static uint8_t buf[1 << 16];
    char l[400], src[320], dst[320], mnt[64];
    alarm(300);                                       /* a hung card: the child dies, its namespace (mount) with it */
    if (unshare(CLONE_NEWNS) || mount(NULL, "/", NULL, MS_REC | MS_PRIVATE, NULL)) {
        snprintf(l, sizeof l, "E %d ns\n", errno); cw_put(out, l); _exit(1);
    }
    /* the partition: DEVp1 of a block device when the kernel made it, else a loop device at the MBR's offset */
    char part[160], node[64] = "";
    int lfd = -1;
    struct stat sb;
    snprintf(part, sizeof part, "%sp1", dev);
    if (stat(part, &sb) || !S_ISBLK(sb.st_mode)) {
        uint64_t off = 0, size = 0;
        int e = mmc_part_find(dev, &off, &size);
        if (!e) e = mmc_loop_attach(dev, off, size, node, sizeof node, &lfd);
        if (e) { snprintf(l, sizeof l, "M %d\n", -e); cw_put(out, l); _exit(1); }
        snprintf(part, sizeof part, "%s", node);
    }
    snprintf(l, sizeof l, "P %s\n", part);
    cw_put(out, l);
    snprintf(mnt, sizeof mnt, CW_MNT "-%d", (int)getpid());
    mkdir(mnt, 0700);
    char opt[48] = "";                                /* file times in EL71's local time, as the firmware writes them */
    if (cw_tz_min) snprintf(opt, sizeof opt, "time_offset=%d", cw_tz_min);
    if (mount(part, mnt, "vfat", MS_NOSUID | MS_NODEV | MS_NOEXEC | MS_NOATIME, opt) &&
        (!opt[0] || mount(part, mnt, "vfat", MS_NOSUID | MS_NODEV | MS_NOEXEC | MS_NOATIME, ""))) {
        snprintf(l, sizeof l, "M %d\n", errno); cw_put(out, l); rmdir(mnt);
        if (lfd >= 0) { ioctl(lfd, LOOP_CLR_FD, 0); unlink(node); }
        _exit(1);
    }
    if (lfd >= 0) { close(lfd); unlink(node); }      /* autoclear: the loop goes with the umount */
    char ok[CW_MAX];
    memset(ok, 0, sizeof ok);
    int first = 0;
    snprintf(dst, sizeof dst, "%s/EL71", mnt);
    mkdir(dst, 0775);
    for (uint32_t i = 0; i < n; i++) {
        const char *sub = pend_sub(kind[i]);
        snprintf(dst, sizeof dst, "%s/EL71/%s", mnt, sub);
        mkdir(dst, 0775);
        struct statvfs v;
        if (!statvfs(dst, &v) && (uint64_t)v.f_bavail * v.f_frsize < (uint64_t)bytes[i] + (1u << 20)) {
            if (!first) first = -ENOSPC;
            break;
        }
        snprintf(src, sizeof src, "%s/%s/%s", base_dir(), sub, name[i]);
        snprintf(dst, sizeof dst, "%s/EL71/%s/%s", mnt, sub, name[i]);
        int a = open(src, O_RDONLY | O_CLOEXEC), b = a < 0 ? -1 : open(dst, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0664);
        int64_t tot = 0;
        int err = a < 0 || b < 0 ? errno : 0;
        while (!err) {
            ssize_t k = read(a, buf, sizeof buf);
            if (k < 0) { err = errno; break; }
            if (!k) break;
            if (write(b, buf, (size_t)k) != k) { err = errno ? errno : EIO; break; }
            tot += k;
        }
        if (!err && fsync(b)) err = errno;
        if (a >= 0) close(a);
        if (b >= 0) close(b);
        struct stat sb;
        if (!err && (stat(dst, &sb) || (uint64_t)sb.st_size != bytes[i] || tot != (int64_t)bytes[i])) err = EIO;
        if (err) { unlink(dst); if (!first) first = -err; if (err == ENOSPC) break; }
        else ok[i] = 1;
    }
    sync();
    if (umount(mnt)) {                                /* not cleanly unmounted: report nothing as written */
        snprintf(l, sizeof l, "U %d\n", errno); cw_put(out, l); _exit(1);
    }
    rmdir(mnt);
    for (uint32_t i = 0; i < n; i++)
        if (ok[i]) { snprintf(l, sizeof l, "O %u\n", i); cw_put(out, l); }
    snprintf(l, sizeof l, "D %d\n", first);
    cw_put(out, l);
    _exit(0);
}

/* 4:\ in Linux file mode (mmc_fs.c): the card's vfat is already mounted (root fd); copy straight into EL71/<sub>/
 * under it - no unmount, no child; the firmware has no FAT cache of the card that could go stale.  Same report. */
static void cw_direct(int root, uint32_t n, const uint32_t *kind, char (*name)[48], const uint32_t *bytes,
                      rsvc_ovl_cardw_t *v)
{
    static uint8_t buf[1 << 16];
    char src[320], dst[320];
    int first = 0;
    mkdirat(root, "EL71", 0775);
    for (uint32_t i = 0; i < n; i++) {
        const char *sub = pend_sub(kind[i]);
        snprintf(dst, sizeof dst, "EL71/%s", sub);
        mkdirat(root, dst, 0775);
        int dfd = openat(root, dst, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        struct statvfs sv;
        if (dfd >= 0 && !fstatvfs(dfd, &sv) && (uint64_t)sv.f_bavail * sv.f_frsize < (uint64_t)bytes[i] + (1u << 20)) {
            close(dfd);
            if (!first) first = -ENOSPC;
            break;
        }
        snprintf(src, sizeof src, "%s/%s/%s", base_dir(), sub, name[i]);
        int a = open(src, O_RDONLY | O_CLOEXEC);
        int b = a < 0 || dfd < 0 ? -1 : openat(dfd, name[i], O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0664);
        int64_t tot = 0;
        int err = a < 0 || b < 0 ? (errno ? errno : EIO) : 0;
        while (!err) {
            ssize_t k = read(a, buf, sizeof buf);
            if (k < 0) { err = errno; break; }
            if (!k) break;
            if (write(b, buf, (size_t)k) != k) { err = errno ? errno : EIO; break; }
            tot += k;
        }
        if (!err && fsync(b)) err = errno;
        if (a >= 0) close(a);
        if (b >= 0) close(b);
        struct stat sb;
        if (!err && (fstatat(dfd, name[i], &sb, 0) || (uint64_t)sb.st_size != bytes[i] || tot != (int64_t)bytes[i])) err = EIO;
        if (err) { if (dfd >= 0) unlinkat(dfd, name[i], 0); if (!first) first = -err; }
        else {
            snprintf(src, sizeof src, "%s/%s/%s", base_dir(), sub, name[i]);
            if (!stat(src, &sb) && (uint64_t)sb.st_size == bytes[i] && !unlink(src)) { v->files++; v->kb += bytes[i] >> 10; }
        }
        if (dfd >= 0) close(dfd);
        if (err == ENOSPC) break;
    }
    v->err = first;
}

static int32_t card_write(uint32_t a)
{
    if (!rsvc_rd(a, 4)) return -RSVC_EFAULT;
    uint32_t size = *(volatile uint32_t *)(uintptr_t)a;
    if (size > sizeof(rsvc_ovl_cardw_t)) size = sizeof(rsvc_ovl_cardw_t);
    if (size < 8 || !rsvc_wr(a, size)) return -RSVC_EFAULT;
    rsvc_ovl_cardw_t v;
    memset(&v, 0, sizeof v);
    v.size = sizeof v;
    if (mmc_card_kind() == RSVC_CARD_NONE) return -RSVC_EINVAL;
    static uint32_t kind[CW_MAX], bytes[CW_MAX];
    static char name[CW_MAX][48];
    uint32_t n = pend_find(0, NULL, NULL, NULL);
    if (n > CW_MAX) n = CW_MAX;
    for (uint32_t i = 0; i < n; i++) pend_find(i, &kind[i], name[i], &bytes[i]);
    if (n && mmc_fs_rootfd() >= 0) {
        uint64_t t0 = mono_ns();
        cw_direct(mmc_fs_rootfd(), n, kind, name, bytes, &v);
        v.ms = (uint32_t)((mono_ns() - t0) / 1000000u);
        v.failed = n - v.files;
        LOGI("ovl", "card write -> 4:\\ (Linux files): %u files (%u KB), %u not, err %d, %u ms", v.files, v.kb, v.failed,
             (int)v.err, v.ms);
    } else if (n) {
        uint64_t t0 = mono_ns();
        char dev[128], part[160] = "?";
        int sh = 0;
        const char *tz = getenv("TZ");
        if ((!tz || !*tz) && fw_tz_shift(time(NULL), &sh) == 0 && sh >= -720 && sh <= 840) cw_tz_min = sh;
        else cw_tz_min = 0;
        if (mmc_suspend(dev, sizeof dev)) return -RSVC_EIO;
        struct stat sb;
        int pp[2] = { -1, -1 };
        char rep[4096];
        size_t rl = 0;
        int ms_err = 0;
        pid_t pid = pipe2(pp, O_CLOEXEC) ? -1 : fork();
        if (pid == 0) { close(pp[0]); cw_child(pp[1], dev, n, kind, name, bytes); }
        if (pid < 0) ms_err = -RSVC_EIO;
        else {
            close(pp[1]);
            for (;;) {
                ssize_t k = read(pp[0], rep + rl, sizeof rep - 1 - rl);
                if (k > 0) { rl += (size_t)k; if (rl >= sizeof rep - 1) break; continue; }
                if (k < 0 && errno == EINTR) continue;
                break;
            }
            int stw;
            while (waitpid(pid, &stw, 0) < 0 && errno == EINTR) { }
        }
        if (pp[0] >= 0) close(pp[0]);
        rep[rl] = 0;
        int rr = mmc_resume();
        v.ms = (uint32_t)((mono_ns() - t0) / 1000000u);
        bool done = false;
        for (char *l = rep; l && *l;) {
            char *e = strchr(l, '\n');
            if (e) *e++ = 0;
            int x = 0;
            if (sscanf(l, "O %d", &x) == 1 && x >= 0 && (uint32_t)x < n) {
                char p[320];
                snprintf(p, sizeof p, "%s/%s/%s", base_dir(), pend_sub(kind[x]), name[x]);
                if (!stat(p, &sb) && (uint64_t)sb.st_size == bytes[x] && !unlink(p)) { v.files++; v.kb += bytes[x] >> 10; }
            } else if (sscanf(l, "D %d", &x) == 1) { done = true; v.err = x; }
            else if (!strncmp(l, "P ", 2)) snprintf(part, sizeof part, "%s", l + 2);
            else if (sscanf(l, "M %d", &x) == 1) { ms_err = -RSVC_ENODEV; LOGW("ovl", "card write: mount %s: %s", part, strerror(x)); }
            else if (sscanf(l, "U %d", &x) == 1) { v.err = -x; LOGE("ovl", "card write: umount: %s (nothing counted)", strerror(x)); }
            else if (sscanf(l, "E %d", &x) == 1) { ms_err = -RSVC_ENODEV; LOGW("ovl", "card write: namespace: %s", strerror(x)); }
            l = e;
        }
        if (!done && !v.err && !ms_err) v.err = -RSVC_EIO;
        v.failed = n - v.files;
        LOGI("ovl", "card write -> %s: %u files (%u KB), %u not, err %d, firmware stopped %u ms%s", part, v.files, v.kb,
             v.failed, (int)v.err, v.ms, rr ? ", device NOT opened again" : "");
        if (rr) v.err = -RSVC_EIO;
        if (ms_err && !v.files) return ms_err;
    }
    memcpy((void *)(uintptr_t)a, &v, size);
    return 0;
}

static int32_t info(uint32_t a)
{
    if (!rsvc_rd(a, 4)) return -RSVC_EFAULT;
    uint32_t size = *(volatile uint32_t *)(uintptr_t)a;
    if (size > sizeof(rsvc_ovl_info_t)) size = sizeof(rsvc_ovl_info_t);
    if (size < 8 || !rsvc_wr(a, size)) return -RSVC_EFAULT;
    rsvc_ovl_info_t v;
    memset(&v, 0, sizeof v);
    v.size = sizeof v;
    v.rec = rc.on ? RSVC_REC_ON : RSVC_REC_OFF;
    v.rec_ms = rc.ms;
    v.rec_frames = rc.frames;
    v.rec_kb = rc.kb;
    v.rec_limit_s = rc.limit_s;
    v.rec_end = rc.end;
    v.fps_x10 = ov.fps_x10;
    v.host_mem_kb = mem_avail_kb();
    char d[256];
    snprintf(d, sizeof d, "%s", base_dir());
    v.disk_free_mb = free_mb(d);
    if (!v.disk_free_mb) {              /* folder not made yet: its parent */
        char *s = strrchr(d, '/');
        if (s && s != d) { *s = 0; v.disk_free_mb = free_mb(d); }
    }
    v.pad_battery = -1;
    if (btpad_enabled()) {
        btpad_snapshot_t s;
        btpad_snapshot(&s);
        v.pad_state = (uint32_t)s.state;
        v.pad_battery = s.battery < 0 || s.battery > 100 ? -1 : s.battery;
    }
    v.volume_db = ov.vol_db;
    v.audio = 1;
    v.presses = ov.presses;
    v.pend_shots = count_files("Screenshots", ".png");
    v.pend_videos = count_files("Videos", ".avi");
    v.card = (uint32_t)mmc_card_kind();
    memcpy((void *)(uintptr_t)a, &v, size);
    return 0;
}

static int32_t frame_copy(uint32_t buf, uint32_t flags)
{
    const uint32_t n = LCD_W * LCD_H * 2;
    if (flags & ~RSVC_OVLF_DIM) return -RSVC_EINVAL;
    if (!rsvc_wr(buf, n)) return -RSVC_EFAULT;
    if (!ov.have_frozen) { ipc_snapshot(ov.frozen); ov.have_frozen = true; }
    uint16_t *o = (uint16_t *)(uintptr_t)buf;
    if (!(flags & RSVC_OVLF_DIM)) { memcpy(o, ov.frozen, n); return 0; }
    for (unsigned i = 0; i < LCD_W * LCD_H; i++) o[i] = (uint16_t)((ov.frozen[i] >> 1) & 0x7BEF);
    return 0;
}

/* ---------------------------------------------------------------- entry */
bool rsvc_ovl_available(void) { return !ovl_off; }

int32_t rsvc_ovl_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    if (ovl_off) return -RSVC_ENOSYS;
    if (!ov.listener) {
        display_add_listener(on_frame);
        ov.listener = true;
        ov.grab_tmr = htimer_new("ovl-grab", grab_expire, NULL);
        ov.restore_tmr = htimer_new("ovl-restore", restore_proc, NULL);
    }
    switch (op) {
    case RSVC_OVL_POLL: {
        uint64_t now = mono_ns();
        if (!ov.last_poll || now - ov.last_poll > ALIVE_NS) LOGI("ovl", "overlay daemon polling (Xbox button -> overlay)");
        ov.last_poll = now;
        if (ov.grab) htimer_mod_in(ov.grab_tmr, GRAB_NS);
        uint32_t n = ov.pending;
        ov.pending = 0;
        return (int32_t)n;
    }
    case RSVC_OVL_GRAB:
        grab_set(a1 != 0);
        if (a1) htimer_mod_in(ov.grab_tmr, GRAB_NS);
        else htimer_stop(ov.grab_tmr);
        return 0;
    case RSVC_OVL_SHOT:      return shot(a1, a2);
    case RSVC_OVL_SHOT_READ: return shot_read(a1, a2, a3);
    case RSVC_OVL_REC:       return rec(a1, a2, a3);
    case RSVC_OVL_INFO:      return info(a1);
    case RSVC_OVL_FRAME:     return frame_copy(a1, a2);
    case RSVC_OVL_VOLUME:    return volume((int32_t)a1);
    case RSVC_OVL_PEND:      return pend_list(a1, a2);
    case RSVC_OVL_PEND_READ: return pend_read(a1, a2, a3);
    case RSVC_OVL_PEND_DONE: return pend_done(a1);
    case RSVC_OVL_CARD_WRITE: return card_write(a1);
    }
    return -RSVC_ENOSYS;
}

void rsvc_ovl_init(bool off)
{
    ovl_off = off;
    if (!off) { input_set_xbox_hook(xbox); input_set_ovl_alive(daemon_alive); }
}

void rsvc_ovl_fini(void)
{
    if (rc.on) {
        LOGI("ovl", "runner exit: finishing the recording");
        rc.end = 0;
        rc.stop = 1;
        rec_wait_end(3000);
    }
}

/* tests */
void rsvc_ovl_test_reset(void)
{
    rsvc_ovl_fini();
    ov.last_poll = 0;
    ov.pending = ov.presses = 0;
    if (ov.grab) grab_set(false);
    ov.have_frozen = false;
    ov.dir[0] = 0;
    ov.last_shot[0] = 0;
    if (ov.vol_db) volume(100);
}
