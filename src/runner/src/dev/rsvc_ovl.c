/* dev/rsvc_ovl.c — runner services 0x700: the game overlay (rsvc_proto.h): Xbox-button trigger, frozen frame,
 * screenshots (PNG), screen recording (AVI: MJPEG 240x320 at 20 fps + PCM 24 kHz stereo of the EL71 mix), the
 * runner's master volume, overlay info (Nokia battery, free space / RAM), gamepad pairing for the overlay's menu.
 * Files go straight onto the memory card when 4:\\ is Linux files (mmc_fs.c: the card's vfat is mounted, the
 * firmware lists it with readdir at every FindFirst, so a new file is seen at once): 4:\\Pictures, 4:\\Videos.
 * Without that (no card, EL71_MMC_FS=0, EL71_OVL_CARD=0): the Nokia folder (base_dir), moved by sd.sh moveshots.
 *
 * Threads: ops and the Xbox hook (input.h EKEY_XBOX, and EKEY_MENU_OVL = the Nokia Menu key while a daemon polls;
 * delivered by input_poll) run on thread F; the recorder is a
 * thread of its own ("ovl-rec": frames from ipc_snapshot(), encoder src/jpeg_enc.c, file writes); the sound tap
 * runs on thread "snd" (an SPSC ring to the recorder).  Nothing but the hook pointer exists before the first
 * call; the recorder thread exists only while recording.
 * Env: EL71_OVL_DIR (the Nokia folder, see rsvc_proto.h), EL71_OVL_CARD=0 (never the card), EL71_REC_FPS (1..30,
 * default 20), EL71_REC_Q (JPEG quality, default 75), EL71_REC_MINFREE_MB (refuse below it, stop below half of it;
 * default 20 on the card, 200 on the Nokia), EL71_RSVC_OVL=0 (off). */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include "btpad.h"
#include "display.h"
#include "exthp.h"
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
#define PS_DIR     "/sys/class/power_supply/"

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

/* the card's folder SUB ("Pictures" / "Videos") when 4:\\ is Linux files: a path through the root fd (O_PATH,
 * /proc/self/fd/N follows it into the helper's mount namespace).  0 = OUT is the folder (made if missing) */
static int card_dir(const char *sub, char *out, unsigned n)
{
    const char *e = getenv("EL71_OVL_CARD");
    int root = mmc_fs_rootfd();
    if (root < 0 || (e && *e == '0')) return -1;
    snprintf(out, n, "/proc/self/fd/%d/%s", root, sub);
    if (mkdir(out, 0775) && errno != EEXIST) { LOGW("ovl", "card folder 4:\\%s: %s", sub, strerror(errno)); return -1; }
    return 0;
}

/* where a new file of this kind goes: the card's folder, else BASE/HOSTSUB.  DESC = the folder as the overlay shows it */
static bool target_dir(const char *cardsub, const char *hostsub, char *out, unsigned n, char *desc, unsigned dn)
{
    if (!card_dir(cardsub, out, n)) { snprintf(desc, dn, "4:\\%s", cardsub); return true; }
    snprintf(out, n, "%s/%s", base_dir(), hostsub);
    snprintf(desc, dn, "%s", base_dir());
    return false;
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

/* D/EL71_YYYYMMDD_HHMMSS[_N].EXT, created exclusively; returns fd or -errno, name in out */
static int new_file(const char *d, const char *ext, char *out, unsigned outsz, char *name, unsigned namesz)
{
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

static uint32_t free_mb(const char *p)          /* of P, or its nearest existing parent (a folder not made yet) */
{
    struct statvfs v;
    char b[320];
    snprintf(b, sizeof b, "%s", p);
    while (statvfs(b, &v)) {
        char *s = strrchr(b, '/');
        if (errno != ENOENT || !s || s == b) return 0;
        *s = 0;
    }
    return (uint32_t)((uint64_t)v.f_bavail * v.f_frsize >> 20);
}

static uint32_t env_u(const char *n, uint32_t def, uint32_t lo, uint32_t hi)
{
    const char *e = getenv(n);
    if (!e || !*e) return def;
    long v = atol(e);
    return v < (long)lo ? lo : v > (long)hi ? hi : (uint32_t)v;
}

static int32_t put_file_info(uint32_t a, const char *name, uint32_t bytes, const char *dir)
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
    snprintf(v.dir, sizeof v.dir, "%s", dir);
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
    char path[320], name[48], d[256], desc[96];
    bool card = target_dir("Pictures", "Screenshots", d, sizeof d, desc, sizeof desc);
    if (free_mb(d) < 2) { LOGW("ovl", "screenshot: %s full", desc); return -RSVC_ENOSPC; }
    int fd = new_file(d, "png", path, sizeof path, name, sizeof name);
    if (fd < 0) return fd == -ENOSPC ? -RSVC_ENOSPC : fd;
    close(fd);
    uint64_t t0 = mono_ns();
    if (png_write_rgb565(path, pix, LCD_W, LCD_H, LCD_W)) {
        unlink(path);
        LOGW("ovl", "screenshot %s\\%s: write failed", desc, name);
        return free_mb(d) < 2 ? -RSVC_ENOSPC : -RSVC_EIO;
    }
    struct stat st;
    uint32_t bytes = stat(path, &st) ? 0 : (uint32_t)st.st_size;
    LOGI("ovl", "screenshot (%s frame) -> %s%s%s, %u bytes, %.1f ms", pix == ov.frozen ? "frozen" : "current", desc,
         card ? "\\" : "/Screenshots/", name, bytes, (mono_ns() - t0) / 1e6);
    return put_file_info(a, name, bytes, desc);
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
    char path[320], name[48], desc[96];
    uint32_t stop_mb;                   /* stop below this much free space */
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
    const uint32_t stop_mb = rc.stop_mb;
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
    if (err) rc.end = err == -ENOSPC ? -RSVC_ENOSPC : -RSVC_EIO, LOGW("ovl", "recording: write error %s", strerror(-err));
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
         rc.name, rc.frames, dups, rc.frames / (double)rc.fps, rc.aframes / (double)AUD_RATE, rc.kb,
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
        return put_file_info(a, rc.name, rc.kb << 10, rc.desc);
    }
    if (rc.on) return -RSVC_EALREADY;
    char vd[256];
    bool card = target_dir("Videos", "Videos", vd, sizeof vd, rc.desc, sizeof rc.desc);
    if (!card) { int r = mkdirs(vd); if (r) return r; }
    uint32_t need = env_u("EL71_REC_MINFREE_MB", card ? 20 : 200, 0, 100000), fr = free_mb(vd);
    if (fr < need) { LOGW("ovl", "recording refused: %u MB free in %s (< %u MB)", fr, rc.desc, need); return -RSVC_ENOSPC; }
    rc.stop_mb = need / 2;
    int fd = new_file(vd, "avi", rc.path, sizeof rc.path, rc.name, sizeof rc.name);
    if (fd < 0) return fd == -ENOSPC ? -RSVC_ENOSPC : fd;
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
    LOGI("ovl", "recording -> %s%s%s (MJPEG %ux%u %u fps q%u + PCM %u Hz stereo, limit %u s, %u MB free, stops below %u MB)",
         rc.desc, card ? "\\" : "/Videos/", rc.name, LCD_W, LCD_H, rc.fps, rc.quality, AUD_RATE, rc.limit_s, fr, rc.stop_mb);
    return put_file_info(a, rc.name, AVI_HDR, rc.desc);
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

/* the Nokia's battery (power_supply sysfs, as sublcd.c): % or -1, charger online */
static int read_ps_int(const char *rel, int *out)
{
    char p[96], b[32];
    snprintf(p, sizeof p, PS_DIR "%s", rel);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = read(fd, b, sizeof b - 1);
    close(fd);
    if (n <= 0) return -1;
    b[n] = 0;
    if (b[0] >= 'A') { *out = !strncmp(b, "Charging", 8) || !strncmp(b, "Full", 4); return 0; }   /* status */
    *out = atoi(b);
    return 0;
}

static void battery(int32_t *pct, uint32_t *chg)
{
    int v = -1, c = 0, x = 0;
    if (read_ps_int("battery/capacity", &v) || v < 0 || v > 100) v = -1;
    if (!read_ps_int("usb/online", &x) && x) c = 1;
    if (!c && !read_ps_int("ac/online", &x) && x) c = 1;
    if (!c && !read_ps_int("battery/status", &x) && x) c = 1;
    *pct = v;
    *chg = (uint32_t)c;
}

static int32_t pad_pair(uint32_t a1)
{
    if (!btpad_enabled()) return -RSVC_ENODEV;
    int r = a1 == RSVC_PAIR_FORGET ? btpad_forget() : btpad_pair_request(a1);
    return r ? -RSVC_ENODEV : 0;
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
    char d[256], desc[96];
    v.files_to = target_dir("Pictures", "Screenshots", d, sizeof d, desc, sizeof desc) ? RSVC_FILES_CARD : RSVC_FILES_HOST;
    if (v.files_to == RSVC_FILES_HOST) snprintf(d, sizeof d, "%s", base_dir());
    v.disk_free_mb = free_mb(d);
    battery(&v.battery, &v.charging);
    v.ext_free_kb = exthp_free() >> 10;
    v.ext_size_kb = exthp_size >> 10;
    v.pad_battery = -1;
    if (btpad_enabled()) {
        btpad_snapshot_t s;
        btpad_snapshot(&s);
        v.pad_state = (uint32_t)s.state;
        v.pad_battery = s.battery < 0 || s.battery > 100 ? -1 : s.battery;
        v.pad_pair_s = s.pair_left_s;
        v.pad_bonded = s.bonded;
    }
    v.volume_db = ov.vol_db;
    v.audio = 1;
    v.presses = ov.presses;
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
    case RSVC_OVL_REC:       return rec(a1, a2, a3);
    case RSVC_OVL_INFO:      return info(a1);
    case RSVC_OVL_FRAME:     return frame_copy(a1, a2);
    case RSVC_OVL_VOLUME:    return volume((int32_t)a1);
    case RSVC_OVL_PAD_PAIR:  return pad_pair(a1);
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
    if (ov.vol_db) volume(100);
}
