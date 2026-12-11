/* dev/mmc_fs.c — drive 4:\ as Linux files: the MMC file system process's dispatcher in C (mmc_fs.h).
 *
 * Firmware layers (EL71v45, ghidra-el71/mmc-fs-redirect.txt): swilib file SWIs -> MMC ops table A080A974 (each method
 * packs a GBS message to the MMC FS process 0x4100 and, when synchronous, waits for msg 0x1A4) -> task handler
 * FUN_a04dbc78 -> dispatcher FUN_a04da284(msg, reply) -> FAT library (RAM FAT + directory cache) -> card driver.
 * Here the DISPATCHER is replaced (hle.tsv slot 310): operations 0x00..0x13, 0x15, 0x16, 0x19, 0x1A, 0x1B run on a
 * Linux directory and fill the 12-byte reply {cookie, u16 error, value} exactly as the native cases do; the task
 * handler still sends the 0x1A2/0x1A4 reply, so sync and async callers, the per-process waits and the 0x4100
 * serialisation stay native.  0x14 (format) is refused.  0x17 mount, 0x18 unmount, 0x1C..0x20 (threshold, media
 * state, drive info, total size, write protect) run the native code (the stub replays the entry), whose slot
 * bookkeeping calls the FAT library's mount / clean unmount / abort (slots 311..313) - no-ops in FS mode, so the
 * firmware never reads or caches a FAT block of the card.  The slot's counters (A8D95C64 +1C open files, +20 open
 * finds) are kept by this file as the native cases do, so the firmware's "Eject card" (0x18) is refused while files
 * are open, as before.  A file operation while the slot is unmounted mounts it first through the native slot mount
 * FUN_a04d98fc (redirected call, return through runner slot 430), like the native lazy mount.
 *
 * Linux side (mmc_fs_start): a directory (--mmc DIR) is used as is; a card (raw microSD /dev/block/mmcblk1 or an
 * image file) is mounted with the kernel's vfat (DEVp1, else a loop device at the MBR partition) by a helper child
 * in a mount namespace of its own (CLONE_NEWNS; nobody else sees the mount).  The runner reaches it through
 * /proc/<child>/root/<mnt> (one O_PATH root fd; every lookup is openat() under it, O_NOFOLLOW, no "..").  At exit the
 * runner closes its files and asks the child to sync + umount; if the runner dies the child sees the pipe close and
 * does the same; if both die the namespace goes away and the kernel unmounts (sync) by itself.  Mount options:
 * utf8 (long names as UTF-8), tz=UTC (FAT time fields = the firmware's local time, written by this file), errors=
 * remount-ro.
 *
 * Names (FUN_a0550898 path conversion, FUN_a0550528 DIR_ENTRY fill, str2ws/ws2str): char paths are per component
 * either cp1252 (8 bit, FUN_a05006de table A0810438) or 0x1F + UTF-8; WSHDR paths are UTF-16.  Paths "4:\a\b", at most
 * 127 characters, trailing dots / backslash dropped, "\.\" refused, wildcards only in FindFirst's last component.
 * Lookup is case-insensitive (vfat does it; on a plain directory this file scans).  DIR_ENTRY: +0 WSHDR folder
 * ("4:" or "4:\dir"), +14 WSHDR name (long name, else 8.3), +28 size, +2C attr, +2E FAT time, +30 FAT date, +32 drive,
 * char folder +34 / name +B5 (only for char FindFirst; entries whose char form does not fit are skipped, as native),
 * +13C search handle (ours: a token).  FSTATS as FUN_a055079c / FUN_a0550818.  Errors: the user codes the native
 * FUN_a0550320 gives (2 not found, 0x65 path not found, 0x11 exists, 0xD denied, 0x1C full, 0x16 invalid, 9 bad fd,
 * 0x18 too many files, 0x66 bad name, 0x68 too long, 0x67 other). */
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mount.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/wait.h>
#include <linux/msdos_fs.h>
#include <linux/fs.h>
#include <linux/loop.h>
#include <sys/sysmacros.h>
#include "dev.h"
#include "hle.h"
#include "log.h"
#include "mem.h"
#include "mmc.h"
#include "mmc_fs.h"
#include "sublcd.h"
#include "timers.h"

/* ---- firmware addresses (EL71v45) ---- */
#define DISP_ENTRY     0xA04DA284u     /* stmdb sp!,{r4-r8,r10,r11,lr}; sub sp,sp,#0x560 */
#define SLOT_MOUNT_FN  0xA04D98FCu     /* FUN_a04d98fc(slot): native slot mount (card checks, FAT mount, notify) */
#define FAT_MOUNT      0xA055435Cu     /* stmdb sp!,{r2-r6,lr}; mov r6,r0 */
#define FAT_UMOUNT     0xA0554500u     /* stmdb sp!,{r3-r5,lr}; mov r5,r0 */
#define FAT_ABORT      0xA05545B0u     /* the same */
#define SLOT0          0xA8D95C64u     /* slot table, 0x28 each: +04 card, +18 mounted, +1C open files, +20 finds */
#define FS_ERRNO       0xA8E2A634u     /* the FAT library's errno (FUN_a0559248), set by FUN_a0550320 */
#define DRIVE_NO       0xA080A92Au     /* u16 MMC drive number (4) */
#define SDHC_FREE_BL   0xA0550E00u     /* SDHC v1.5 patch: bl A13D2FE8 (free space / 16 above 4 GB) */
#define SDHC_FREE_FLAG 0xA8D8053Fu     /* its flag byte: 1 = the free-space value is in 16-byte units */
#define CONT_SLOT      430             /* runtime slot: return from the native slot mount (free: gpu 420..422) */

/* EL71_MMC_FS unset: Linux files (el71.conf EL71_MMC_FS=0: the firmware's own FAT on the native card model, no HLE) */
#ifndef MMC_FS_DEFAULT
#define MMC_FS_DEFAULT 1
#endif
#define NFD   25                       /* MMC handles 0..24 (driver table) */
#define NFIND 64
#define FIND_TOKEN 0xF5D00000u
#define WMAX  0x80                     /* path / name limit in UTF-16 units */

/* user error codes (FUN_a0550320) */
enum { E_NOENT = 2, E_BADF = 9, E_ACCES = 0xD, E_EXIST = 0x11, E_INVAL = 0x16, E_MFILE = 0x18, E_NOSPC = 0x1C,
       E_ROFS = 0x1E, E_NOPATH = 0x65, E_BADNAME = 0x66, E_OTHER = 0x67, E_LONG = 0x68 };

static struct {
    int on;                            /* FS mode active */
    int root;                          /* O_PATH fd of the card's root */
    bool vfat;                         /* FAT ioctls work (kernel vfat) */
    pid_t helper;                      /* mount child (0: none - plain directory) */
    int hpipe;                         /* write end: closing = unmount */
    int hrep;                          /* read end of the child's reports */
    char desc[200];
    struct { int fd; uint16_t flags; bool wrote; } f[NFD];
    struct { uint32_t de; DIR *d; uint16_t pat[WMAX + 1]; int plen; uint16_t folder[WMAX + 1]; int flen; bool uni;
             uint64_t last; } fi[NFIND];
    uint64_t seq;
    struct { uint32_t r0, r1, lr; bool tried; } cont;
    uint64_t n_op[0x21], b_rd, b_wr;
    bool log;
} fs = { .root = -1, .hpipe = -1, .hrep = -1 };

bool mmc_fs_active(void) { return fs.on; }
int mmc_fs_rootfd(void) { return fs.on ? fs.root : -1; }
const char *mmc_fs_desc(void) { return fs.desc; }

/* ---------------------------------------------------------------- guest memory helpers */
static inline uint32_t g32(uint32_t a) { return *(volatile uint32_t *)(uintptr_t)a; }
static inline uint16_t g16(uint32_t a) { return *(volatile uint16_t *)(uintptr_t)a; }
static inline void p32(uint32_t a, uint32_t v) { *(volatile uint32_t *)(uintptr_t)a = v; }
static inline void p16(uint32_t a, uint16_t v) { *(volatile uint16_t *)(uintptr_t)a = v; }
static inline void p8(uint32_t a, uint8_t v) { *(volatile uint8_t *)(uintptr_t)a = v; }

static int drive_no(void) { return mem_readable(DRIVE_NO, 2) ? (int16_t)g16(DRIVE_NO) : 4; }

static void slot_add(unsigned off, int d)
{
    uint32_t a = SLOT0 + off;
    if (!mem_writable(a, 4)) return;
    uint32_t v = g32(a);
    if (d < 0 && !v) return;
    p32(a, v + (uint32_t)d);
}

/* ---------------------------------------------------------------- characters */
static const uint16_t cp1252_hi[32] = {
    0x20AC, 0xFFFF, 0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021, 0x02C6, 0x2030, 0x0160, 0x2039, 0x0152, 0xFFFF,
    0x017D, 0xFFFF, 0xFFFF, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x02DC, 0x2122, 0x0161, 0x203A,
    0x0153, 0xFFFF, 0x017E, 0x0178 };

static uint16_t cp_to_u(uint8_t c)
{
    if (c < 0x80 || c >= 0xA0) return c;
    uint16_t u = cp1252_hi[c - 0x80];
    return u == 0xFFFF ? c : u;
}
/* -1 = not representable */
static int u_to_cp(uint16_t u)
{
    if (u < 0x80 || (u >= 0xA0 && u < 0x100)) return u;
    unsigned hi = u >> 8;
    if (hi == 1 || hi == 2 || hi == 0x20 || hi == 0x21)
        for (int i = 0; i < 32; i++) if (cp1252_hi[i] == u) return 0x80 + i;
    return -1;
}

/* UTF-8 -> UTF-16 (surrogates for > U+FFFF, invalid bytes as U+FFFD); returns units written or -1 if > max */
static int utf8_to_u16(const char *s, size_t n, uint16_t *w, int max)
{
    int k = 0;
    const uint8_t *p = (const uint8_t *)s, *e = p + n;
    while (p < e && *p) {
        uint32_t c = *p++;
        int more = 0;
        if (c >= 0xF0 && c < 0xF8) { c &= 7; more = 3; }
        else if (c >= 0xE0) { c &= 15; more = 2; }
        else if (c >= 0xC0) { c &= 31; more = 1; }
        else if (c >= 0x80) c = 0xFFFD;
        for (; more && p < e && (*p & 0xC0) == 0x80; more--) c = c << 6 | (*p++ & 63);
        if (more) c = 0xFFFD;
        if (c >= 0x10000) {
            if (k + 2 > max) return -1;
            c -= 0x10000;
            w[k++] = (uint16_t)(0xD800 | c >> 10);
            w[k++] = (uint16_t)(0xDC00 | (c & 0x3FF));
        } else {
            if (k + 1 > max) return -1;
            w[k++] = (uint16_t)c;
        }
    }
    return k;
}

/* UTF-16 -> UTF-8, NUL terminated; -1 if it does not fit */
static int u16_to_utf8(const uint16_t *w, int n, char *o, size_t max)
{
    size_t k = 0;
    for (int i = 0; i < n; i++) {
        uint32_t c = w[i];
        if (c >= 0xD800 && c < 0xDC00 && i + 1 < n && w[i + 1] >= 0xDC00 && w[i + 1] < 0xE000)
            c = 0x10000 + ((c - 0xD800) << 10) + (w[++i] - 0xDC00);
        uint8_t b[4];
        int m;
        if (c < 0x80) { b[0] = (uint8_t)c; m = 1; }
        else if (c < 0x800) { b[0] = 0xC0 | c >> 6; b[1] = 0x80 | (c & 63); m = 2; }
        else if (c < 0x10000) { b[0] = 0xE0 | c >> 12; b[1] = 0x80 | (c >> 6 & 63); b[2] = 0x80 | (c & 63); m = 3; }
        else { b[0] = 0xF0 | c >> 18; b[1] = 0x80 | (c >> 12 & 63); b[2] = 0x80 | (c >> 6 & 63); b[3] = 0x80 | (c & 63); m = 4; }
        if (k + m + 1 > max) return -1;
        memcpy(o + k, b, m);
        k += m;
    }
    o[k] = 0;
    return (int)k;
}

static uint16_t fold(uint16_t c)
{
    if (c >= 'a' && c <= 'z') return c - 32;
    if (c >= 0xE0 && c <= 0xFE && c != 0xF7) return c - 32;
    if (c == 0xFF) return 0x178;
    if (c >= 0x430 && c <= 0x44F) return c - 32;
    if (c >= 0x450 && c <= 0x45F) return c - 80;
    if (c >= 0x100 && c <= 0x17F && (c & 1) && c != 0x131 && c != 0x138 && c != 0x149) return c - 1;
    return c;
}

static bool ws_eq_ci(const uint16_t *a, int na, const uint16_t *b, int nb)
{
    if (na != nb) return false;
    for (int i = 0; i < na; i++) if (fold(a[i]) != fold(b[i])) return false;
    return true;
}

/* DOS wildcard match, case-insensitive ('*' any run, '?' one character) */
static bool wild(const uint16_t *p, int np, const uint16_t *s, int ns)
{
    int pi = 0, si = 0, star = -1, mark = 0;
    while (si < ns) {
        if (pi < np && (p[pi] == '?' || fold(p[pi]) == fold(s[si]))) { pi++; si++; }
        else if (pi < np && p[pi] == '*') { star = pi++; mark = si; }
        else if (star >= 0) { pi = star + 1; si = ++mark; }
        else return false;
    }
    while (pi < np && p[pi] == '*') pi++;
    return pi == np;
}
static bool match_pat(const uint16_t *p, int np, const uint16_t *s, int ns)
{
    if (wild(p, np, s, ns)) return true;
    /* DOS: "name.*" also matches "name" without an extension ("*.*" = everything) */
    if (np >= 2 && p[np - 1] == '*' && p[np - 2] == '.') {
        bool dot = false;
        for (int i = 0; i < ns; i++) if (s[i] == '.') dot = true;
        if (!dot) return wild(p, np - 2, s, ns);
    }
    return false;
}

/* ---------------------------------------------------------------- guest paths */
/* char path (str2ws: per component, separators / \ : included; 0x1F + UTF-8 or cp1252) or WSHDR -> UTF-16 */
static int g_path_u16(uint32_t cp, uint32_t wp, uint16_t *w)
{
    if ((cp == 0) == (wp == 0)) return -E_INVAL;
    int k = 0;
    if (wp) {
        if (!mem_readable(wp, 0x14)) return -E_INVAL;
        uint32_t body = g32(wp);
        if (!mem_readable(body, 2)) return -E_INVAL;
        unsigned n = g16(body);
        if (n >= WMAX) return -E_LONG;
        if (!mem_readable(body, (n + 1) * 2)) return -E_INVAL;
        for (unsigned i = 0; i < n; i++) w[k++] = g16(body + 2 + 2 * i);
        return k;
    }
    char s[WMAX];
    int n = 0;
    while (n < WMAX - 1 && mem_readable(cp + n, 1) && (s[n] = *(volatile char *)(uintptr_t)(cp + n))) n++;
    s[n] = 0;
    for (int a = 0; a < n;) {
        int b = a;
        while (b < n && s[b] != '/' && s[b] != '\\' && s[b] != ':') b++;
        if (b < n) b++;                                   /* chunk includes its separator */
        if (s[a] == 0x1F) {
            int m = utf8_to_u16(s + a + 1, (size_t)(b - a - 1), w + k, WMAX - k);
            if (m < 0) return -E_LONG;
            k += m;
        } else {
            for (int i = a; i < b; i++) { if (k >= WMAX) return -E_LONG; w[k++] = cp_to_u((uint8_t)s[i]); }
        }
        a = b;
    }
    return k;
}

typedef struct {
    uint16_t w[WMAX + 1];       /* normalized firmware path, UTF-16 ("4:\a\b") */
    int n;
    char rel[WMAX * 4 + 8];     /* path below the root, UTF-8, '/' separated ("" = root) */
} gpath_t;

/* FUN_a0550898: 0 or -error.  wild: wildcards allowed in the last component (FindFirst) */
static char last_path[WMAX * 4 + 8];     /* for the log */
static int g_path(uint32_t cp, uint32_t wp, gpath_t *g, bool wildok)
{
    int n = g_path_u16(cp, wp, g->w);
    if (n >= 0) u16_to_utf8(g->w, n, last_path, sizeof last_path); else last_path[0] = 0;
    if (n < 0) return n;
    while (n > 1 && g->w[n - 1] == '.') n--;              /* trailing dots */
    if (n > 3 && g->w[n - 1] == '\\') n--;
    if (n < 2 || g->w[1] != ':' || (n > 2 && g->w[2] != '\\')) return -E_BADNAME;
    int lastsep = -1;
    for (int i = 2; i < n; i++) {
        uint16_t c = g->w[i];
        if (c == '\\' || c == '/') {
            g->w[i] = '\\';
            lastsep = i;
            if (i + 1 < n && g->w[i + 1] == '.' && (i + 2 == n || g->w[i + 2] == '\\' || g->w[i + 2] == '/' ||
                                                    g->w[i + 2] == '.'))
                return -E_BADNAME;                        /* "." / ".." components */
            if (i + 1 < n && (g->w[i + 1] == '\\' || g->w[i + 1] == '/')) return -E_BADNAME;
        } else if (c < 0x20 || c == ':') return -E_BADNAME;
    }
    for (int i = 2; i < n; i++)
        if ((g->w[i] == '*' || g->w[i] == '?') && (!wildok || i < lastsep)) return wildok ? -E_BADNAME : -E_OTHER;
    g->n = n;
    g->w[n] = 0;
    int s = n > 3 ? 3 : n;
    uint16_t t[WMAX];
    int m = 0;
    for (int i = s; i < n; i++) t[m++] = g->w[i] == '\\' ? '/' : g->w[i];
    if (u16_to_utf8(t, m, g->rel, sizeof g->rel) < 0) return -E_LONG;
    return 0;
}

/* ---------------------------------------------------------------- host lookup (case-insensitive) */
static int ci_find(int dfd, const char *name, char *out, size_t max)
{
    uint16_t a[WMAX * 2], b[WMAX * 2];
    int na = utf8_to_u16(name, strlen(name), a, WMAX * 2);
    if (na < 0) return -ENAMETOOLONG;
    int fd = openat(dfd, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return -errno;
    DIR *d = fdopendir(fd);
    if (!d) { int e = errno; close(fd); return -e; }
    struct dirent *de;
    int r = -ENOENT;
    while ((de = readdir(d))) {
        int nb = utf8_to_u16(de->d_name, strlen(de->d_name), b, WMAX * 2);
        if (nb > 0 && ws_eq_ci(a, na, b, nb) && strlen(de->d_name) < max) { strcpy(out, de->d_name); r = 0; break; }
    }
    closedir(d);
    return r;
}

/* walk REL to its parent folder: *dfd (close if != fs.root), LAST = the existing entry's real name if there is one
 * (case-insensitive), else the name as given.  -E_NOPATH: a folder on the way is missing. */
static int walk(const char *rel, int *dfd, char *last, size_t lmax)
{
    char buf[WMAX * 4 + 8], real[NAME_MAX + 1];
    snprintf(buf, sizeof buf, "%s", rel);
    int d = fs.root;
    char *p = buf;
    for (;;) {
        char *sl = strchr(p, '/');
        if (!sl) break;
        *sl = 0;
        int nd = openat(d, p, O_PATH | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        if (nd < 0 && errno == ENOENT && !ci_find(d, p, real, sizeof real))
            nd = openat(d, real, O_PATH | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        if (d != fs.root) close(d);
        if (nd < 0) return errno == ENOENT || errno == ENOTDIR ? -E_NOPATH : -E_OTHER;
        d = nd;
        p = sl + 1;
    }
    struct stat sb;
    if (strlen(p) >= lmax) { if (d != fs.root) close(d); return -E_LONG; }
    strcpy(last, p);
    if (*p && fstatat(d, p, &sb, AT_SYMLINK_NOFOLLOW) && errno == ENOENT) ci_find(d, p, last, lmax);
    *dfd = d;
    return 0;
}

static int map_errno(int e)
{
    switch (e) {
    case ENOENT: return E_NOENT;
    case EEXIST: return E_EXIST;
    case EACCES: case EPERM: case EISDIR: case ENOTDIR: case ENOTEMPTY: case EBUSY: case ETXTBSY: return E_ACCES;
    case ENOSPC: case EFBIG: case EDQUOT: return E_NOSPC;
    case EROFS: return E_ROFS;
    case EBADF: return E_BADF;
    case EMFILE: case ENFILE: return E_MFILE;
    case EINVAL: return E_INVAL;
    case ENAMETOOLONG: return E_LONG;
    default: return E_OTHER;
    }
}

/* FAT attributes of an entry (vfat ioctl, else made up from the mode) */
static unsigned attr_of(int dfd, const char *name, const struct stat *sb)
{
    unsigned a = S_ISDIR(sb->st_mode) ? ATTR_DIR : ATTR_ARCH;
    if (fs.vfat) {
        int fd = openat(dfd, *name ? name : ".", O_RDONLY | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK);
        if (fd >= 0) {
            uint32_t v = 0;
            if (!ioctl(fd, FAT_IOCTL_GET_ATTRIBUTES, &v)) a = v & 0x3F;
            close(fd);
            return a;
        }
    }
    if (!(sb->st_mode & S_IWUSR)) a |= ATTR_RO;
    if (name[0] == '.') a |= ATTR_HIDDEN;
    return a;
}

static void dos_time(time_t t, uint16_t *date, uint16_t *tm)
{
    struct tm g;
    gmtime_r(&t, &g);                                     /* tz=UTC mount: st_mtime carries the FAT fields */
    if (g.tm_year < 80) { *date = (1 << 5) | 1; *tm = 0; return; }
    if (g.tm_year > 207) g.tm_year = 207;
    *date = (uint16_t)((g.tm_year - 80) << 9 | (g.tm_mon + 1) << 5 | g.tm_mday);
    *tm = (uint16_t)(g.tm_hour << 11 | g.tm_min << 5 | g.tm_sec / 2);
}
static time_t dos_to_time(uint16_t date, uint16_t tm)
{
    struct tm g;
    memset(&g, 0, sizeof g);
    g.tm_year = 80 + (date >> 9);
    g.tm_mon = ((date >> 5) & 15) - 1;
    g.tm_mday = date & 31;
    g.tm_hour = tm >> 11;
    g.tm_min = (tm >> 5) & 63;
    g.tm_sec = (tm & 31) * 2;
    return timegm(&g);
}
/* "now" in the firmware's local time, in the tz=UTC convention of the mount */
static time_t local_now(void)
{
    time_t t = time(NULL);
    int min = 0;
    if (fw_tz_shift(t, &min) == 0 && min >= -720 && min <= 840) t += (time_t)min * 60;
    return t;
}
static void stamp(int fd)
{
    struct timespec ts[2] = { { 0, UTIME_OMIT }, { local_now(), 0 } };
    futimens(fd, ts);
}

/* ---------------------------------------------------------------- WSHDR / DIR_ENTRY / FSTATS */
static bool ws_set(uint32_t ws, const uint16_t *w, int n)
{
    if (!mem_readable(ws, 0x14)) return false;
    uint32_t body = g32(ws);
    unsigned maxl = g16(ws + 0x10);
    if (!maxl || maxl > 0x400) maxl = 0x81;
    if ((unsigned)n > maxl - 1 || !mem_writable(body, (n + 1) * 2)) return false;
    for (int i = 0; i < n; i++) p16(body + 2 + 2 * i, w[i]);
    p16(body, (uint16_t)n);
    if (mem_writable(body + 2 + 2 * n, 2)) p16(body + 2 + 2 * n, 0);
    return true;
}

/* FUN_a056ec70: one chunk -> cp1252, or 0x1F + UTF-8 when a character has no cp1252 code.  Appends at O[*k]. */
static bool chunk_to_char(const uint16_t *w, int n, char *o, int *k, int max)
{
    int room = max - *k;
    if (n > room) return false;
    bool ok = true;
    for (int i = 0; i < n; i++) if (u_to_cp(w[i]) < 0) ok = false;
    if (ok) {
        for (int i = 0; i < n; i++) o[(*k)++] = (char)u_to_cp(w[i]);
        o[*k] = 0;
        return true;
    }
    if (room < 2) return false;
    o[*k] = 0x1F;
    int m = u16_to_utf8(w, n, o + *k + 1, (size_t)(room - 1));
    if (m < 0) return false;
    *k += 1 + m;
    return true;
}
/* ws2str: chunks end after / \ : */
static bool ws_to_char(const uint16_t *w, int n, char *o, int max)
{
    int k = 0, a = 0;
    o[0] = 0;
    for (int i = 0; i < n; i++)
        if (i == n - 1 || w[i] == '/' || w[i] == '\\' || w[i] == ':') {
            if (!chunk_to_char(w + a, i + 1 - a, o, &k, max)) return false;
            a = i + 1;
        }
    return true;
}

static void put_cstr(uint32_t a, const char *s, int max)
{
    int n = (int)strlen(s);
    if (n >= max) n = max - 1;
    for (int i = 0; i < n; i++) p8(a + i, (uint8_t)s[i]);
    p8(a + n, 0);
}

/* fill DIR_ENTRY DE from one host entry; false = skip it (as FUN_a0550528 returning 0) */
static bool de_fill(uint32_t de, int slot, int dfd, const char *name, const uint16_t *nw, int nn)
{
    struct stat sb;
    if (fstatat(dfd, name, &sb, AT_SYMLINK_NOFOLLOW) || !(S_ISDIR(sb.st_mode) || S_ISREG(sb.st_mode))) return false;
    unsigned attr = attr_of(dfd, name, &sb);
    if (attr & ATTR_VOLUME) return false;
    uint16_t date, tm;
    dos_time(sb.st_mtime, &date, &tm);
    ws_set(de, NULL, 0);
    ws_set(de + 0x14, NULL, 0);
    p8(de + 0x34, 0);
    p8(de + 0xB5, 0);
    p16(de + 0x2C, (uint16_t)attr);
    p16(de + 0x2E, tm);
    p16(de + 0x30, date);
    p32(de + 0x28, S_ISDIR(sb.st_mode) ? 0 : (uint32_t)sb.st_size);
    p16(de + 0x32, (uint16_t)drive_no());
    if (!ws_set(de, fs.fi[slot].folder, fs.fi[slot].flen) || !ws_set(de + 0x14, nw, nn)) return false;
    if (fs.fi[slot].uni) return true;
    char fo[WMAX + 1], fn[WMAX + 1];
    if (!ws_to_char(fs.fi[slot].folder, fs.fi[slot].flen, fo, WMAX)) return false;
    int k = 0;
    fn[0] = 0;
    if (!chunk_to_char(nw, nn, fn, &k, WMAX)) return false;
    if (strlen(fo) + strlen(fn) + 1 >= WMAX) return false;
    put_cstr(de + 0x34, fo, WMAX);
    put_cstr(de + 0xB5, fn, WMAX);
    return true;
}

/* FSTATS: by path (FUN_a055079c) or by handle (FUN_a0550818) */
static void fstats_fill(uint32_t st, const struct stat *sb, unsigned attr, bool byfd, uint32_t clsize)
{
    uint16_t date, tm;
    dos_time(sb->st_mtime, &date, &tm);
    uint32_t m = byfd ? 0 : 0x80;
    if (attr & ATTR_DIR) m = byfd ? 0x4000 : 0x4080;
    if (!(attr & (ATTR_DIR | ATTR_VOLUME))) m |= 0x8000;
    if (attr & ATTR_RO) m |= 0x100;
    uint32_t dt = (uint32_t)date | (uint32_t)tm << 16;
    p32(st + 0, m);
    p32(st + 4, S_ISDIR(sb->st_mode) ? 0 : (uint32_t)sb->st_size);
    p32(st + 8, byfd ? clsize : 0x200);
    p32(st + 0xC, dt);
    p32(st + 0x10, dt);
    p32(st + 0x14, dt);
    p16(st + 0x18, (uint16_t)attr);
}

/* ---------------------------------------------------------------- operations */
typedef struct { int err; uint32_t val; } res_t;
#define OK(v) ((res_t){ 0, (v) })
#define ER(e, v) ((res_t){ (e), (v) })

static int stat_path(const gpath_t *g, struct stat *sb, unsigned *attr)
{
    int d;
    char last[NAME_MAX + 1];
    int r = walk(g->rel, &d, last, sizeof last);
    if (r) return r;
    r = fstatat(d, *last ? last : ".", sb, AT_SYMLINK_NOFOLLOW) ? -map_errno(errno) : 0;
    if (!r && attr) *attr = *last ? attr_of(d, last, sb) : ATTR_DIR;
    if (d != fs.root) close(d);
    return r;
}

static int fd_of(int h) { return h >= 0 && h < NFD && fs.f[h].fd > 0 ? fs.f[h].fd - 1 : -1; }

static res_t op_open(uint32_t p)
{
    gpath_t g;
    unsigned fl = g16(p + 0xC) & ~0x20u, mode = g16(p + 0xE);
    int r = g_path(g32(p + 4), g32(p + 8), &g, false);
    if (r) return ER(-r, 0xFFFF);
    unsigned acc = fl & 3;
    bool wr = acc != 0;
    if (fl & 0xFFFF30E0u) return ER(E_INVAL, 0xFFFF);
    if (((fl & 0x200) && !wr) || ((fl & 8) && !wr) || ((fl & 0x400) && !(fl & 0x100)) || acc == 3 ||
        ((fl & 0x200) && (fl & 8)))
        return ER(E_ACCES, 0xFFFF);
    int h = 0;
    while (h < NFD && fs.f[h].fd > 0) h++;
    if (h == NFD) return ER(E_MFILE, 0xFFFF);
    int d;
    char last[NAME_MAX + 1];
    r = walk(g.rel, &d, last, sizeof last);
    if (r) return ER(-r, 0xFFFF);
    if (!*last) { if (d != fs.root) close(d); return ER(E_ACCES, 0xFFFF); }
    int hf = acc == 0 ? O_RDONLY : acc == 1 ? O_WRONLY : O_RDWR;
    hf |= O_NOFOLLOW | O_CLOEXEC | O_LARGEFILE;
    struct stat sb;
    int fd = -1, err = 0;
    if (!fstatat(d, last, &sb, AT_SYMLINK_NOFOLLOW)) {
        unsigned a = attr_of(d, last, &sb);
        if (S_ISDIR(sb.st_mode) || !S_ISREG(sb.st_mode)) err = E_ACCES;
        else if ((fl & 0x500) == 0x500) err = E_EXIST;
        else if (wr && (a & ATTR_RO)) err = E_ACCES;
        else {
            fd = openat(d, last, hf | ((fl & 0x200) ? O_TRUNC : 0));
            if (fd < 0) err = map_errno(errno);
        }
    } else if (errno != ENOENT) err = map_errno(errno);
    else if (!(fl & 0x100)) err = E_NOENT;
    else if (!wr) err = E_ACCES;
    else if ((mode & ~0x180u) || !mode) err = E_INVAL;
    else {
        fd = openat(d, last, hf | O_CREAT | O_EXCL, 0666);
        if (fd < 0) err = map_errno(errno);
        else {
            if (mode == 0x80 && fs.vfat) { uint32_t v = ATTR_RO | ATTR_ARCH; ioctl(fd, FAT_IOCTL_SET_ATTRIBUTES, &v); }
            stamp(fd);
        }
    }
    if (d != fs.root) close(d);
    if (err) return ER(err, 0xFFFF);
    if (fl & 8) lseek(fd, 0, SEEK_END);
    fs.f[h].fd = fd + 1;
    fs.f[h].flags = (uint16_t)fl;
    fs.f[h].wrote = (fl & 0x200) != 0;
    slot_add(0x1C, +1);
    return OK((uint32_t)h);
}

static void fclose_h(int h)
{
    int fd = fd_of(h);
    if (fd < 0) return;
    if (fs.f[h].wrote) stamp(fd);
    close(fd);
    fs.f[h].fd = 0;
}

static res_t op_close(uint32_t p)
{
    int h = (int16_t)g16(p + 4);
    if (fd_of(h) < 0) return ER(E_BADF, 0xFFFF);
    fclose_h(h);
    slot_add(0x1C, -1);
    return OK(0);
}

static res_t op_rw(uint32_t p, bool wr, bool small)
{
    int h = (int16_t)g16(p + 4), fd = fd_of(h);
    uint32_t buf = g32(p + 8), len = g32(p + 12);
    uint32_t bad = small ? 0xFFFF : 0xFFFFFFFFu;
    if (small ? len > 0xFFFF : len > 0x1000000) return ER(E_INVAL, bad);
    if (!buf) return ER(E_INVAL, bad);
    if (fd < 0) return ER(E_BADF, bad);
    if (!len) return OK(0);
    if (wr ? !mem_readable(buf, len) : !mem_writable(buf, len)) return ER(E_INVAL, bad);
    uint32_t done = 0;
    while (done < len) {
        ssize_t k = wr ? write(fd, (void *)(uintptr_t)(buf + done), len - done)
                       : read(fd, (void *)(uintptr_t)(buf + done), len - done);
        if (k < 0) {
            if (errno == EINTR) continue;
            if (!done) return ER(map_errno(errno), bad);
            break;
        }
        if (!k) break;
        done += (uint32_t)k;
    }
    if (wr) { fs.f[h].wrote = true; fs.b_wr += done; } else fs.b_rd += done;
    if (wr && done < len && !done) return ER(E_NOSPC, bad);
    return OK(done);
}

static res_t op_lseek(uint32_t p)
{
    int h = (int16_t)g16(p + 4), fd = fd_of(h);
    int32_t off = (int32_t)g32(p + 8);
    int wh = (int16_t)g16(p + 12);
    uint32_t xe = g32(p + 16);
    res_t r;
    if (fd < 0) r = ER(E_BADF, 0xFFFFFFFFu);
    else if (wh < 0 || wh > 2) r = ER(E_INVAL, 0xFFFFFFFFu);
    else {
        off_t o = lseek(fd, (off_t)off, wh == 0 ? SEEK_SET : wh == 1 ? SEEK_CUR : SEEK_END);
        r = o < 0 || o > 0xFFFFFFFFll ? ER(o < 0 ? map_errno(errno) : E_INVAL, 0xFFFFFFFFu) : OK((uint32_t)o);
    }
    if (xe && mem_writable(xe, 2)) p16(xe, r.err ? (r.err == E_INVAL ? 1 : 0xFFFF) : 0);
    return r;
}

static res_t op_mkdir_rmdir(uint32_t p, bool mk)
{
    gpath_t g;
    int r = g_path(g32(p + 4), g32(p + 8), &g, false);
    if (r) return ER(-r == E_BADNAME && !mk ? 0x65 : -r, 0);
    int d;
    char last[NAME_MAX + 1];
    r = walk(g.rel, &d, last, sizeof last);
    if (r) return ER(-r, 0);
    int e = 0;
    if (!*last) e = mk ? E_EXIST : E_ACCES;
    else if (mk) {
        if (mkdirat(d, last, 0777)) e = map_errno(errno);
        else {
            int fd = openat(d, last, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
            if (fd >= 0) { stamp(fd); close(fd); }
        }
    } else if (unlinkat(d, last, AT_REMOVEDIR)) e = map_errno(errno);
    if (d != fs.root) close(d);
    return e ? ER(e, 0) : OK(1);
}

static res_t op_unlink(uint32_t p)
{
    gpath_t g;
    int r = g_path(g32(p + 4), g32(p + 8), &g, false);
    if (r) return ER(-r, 0);
    int d;
    char last[NAME_MAX + 1];
    r = walk(g.rel, &d, last, sizeof last);
    if (r) return ER(-r, 0);
    struct stat sb;
    int e = 0;
    if (!*last) e = E_ACCES;
    else if (fstatat(d, last, &sb, AT_SYMLINK_NOFOLLOW)) e = map_errno(errno);
    else if (S_ISDIR(sb.st_mode) || (attr_of(d, last, &sb) & ATTR_RO)) e = E_ACCES;
    else if (unlinkat(d, last, 0)) e = map_errno(errno);
    if (d != fs.root) close(d);
    return e ? ER(e, 0) : OK(1);
}

static res_t op_move(uint32_t p)
{
    gpath_t a, b;
    int r = g_path(g32(p + 4), g32(p + 8), &a, false);
    if (!r) r = g_path(g32(p + 12), g32(p + 16), &b, false);
    if (r) return ER(-r, 0);
    int da, db;
    char la[NAME_MAX + 1], lb[NAME_MAX + 1];
    if ((r = walk(a.rel, &da, la, sizeof la))) return ER(-r, 0);
    if ((r = walk(b.rel, &db, lb, sizeof lb))) { if (da != fs.root) close(da); return ER(-r, 0); }
    struct stat sa, sb;
    int e = 0;
    if (!*la || !*lb) e = E_ACCES;
    else if (fstatat(da, la, &sa, AT_SYMLINK_NOFOLLOW)) e = map_errno(errno);
    else if (!fstatat(db, lb, &sb, AT_SYMLINK_NOFOLLOW)) {
        if (sa.st_ino != sb.st_ino || sa.st_dev != sb.st_dev) e = E_EXIST;
        else {                                /* the same entry: a case-only rename, use the requested spelling */
            const char *s = strrchr(b.rel, '/');
            snprintf(lb, sizeof lb, "%s", s ? s + 1 : b.rel);
            if (strcmp(la, lb) && renameat(da, la, db, lb)) e = map_errno(errno);
        }
    } else if (renameat(da, la, db, lb)) e = map_errno(errno);
    if (da != fs.root) close(da);
    if (db != fs.root) close(db);
    return e ? ER(e, 0) : OK(1);
}

static res_t op_stat(uint32_t p)                         /* 0x09: path -> FSTATS */
{
    gpath_t g;
    uint32_t st = g32(p + 12);
    int r = g_path(g32(p + 4), g32(p + 8), &g, false);
    if (!r && (!st || !mem_writable(st, 0x1C))) r = -E_INVAL;
    if (r) return ER(-r, 0xFFFF);
    struct stat sb;
    unsigned attr;
    if ((r = stat_path(&g, &sb, &attr))) return ER(-r, 0xFFFF);
    fstats_fill(st, &sb, attr, false, 0);
    return OK(0);
}

static res_t op_fstat(uint32_t p)                        /* 0x0A: handle -> FSTATS */
{
    int fd = fd_of((int16_t)g16(p + 4));
    uint32_t st = g32(p + 8);
    if (!st || !mem_writable(st, 0x1C)) return ER(E_INVAL, 0xFFFF);
    if (fd < 0) return ER(E_BADF, 0xFFFF);
    struct stat sb;
    if (fstat(fd, &sb)) return ER(map_errno(errno), 0xFFFF);
    unsigned attr = ATTR_ARCH;
    uint32_t v;
    if (fs.vfat && !ioctl(fd, FAT_IOCTL_GET_ATTRIBUTES, &v)) attr = v & 0x3F;
    else if (!(sb.st_mode & S_IWUSR)) attr |= ATTR_RO;
    struct statvfs vf;
    uint32_t cl = !fstatvfs(fs.root, &vf) ? (uint32_t)vf.f_bsize : 0x8000;
    fstats_fill(st, &sb, attr, true, cl);
    return OK(0);
}

static res_t op_getattr(uint32_t p, bool isdir)          /* 0x15 GetFileAttrib / 0x12 isdir */
{
    gpath_t g;
    uint32_t out = isdir ? 0 : g32(p + 12);
    int r = g_path(g32(p + 4), g32(p + 8), &g, false);
    if (!r && !isdir && (!out || !mem_writable(out, 1))) r = -E_INVAL;
    if (r) return ER(-r, 0);
    struct stat sb;
    unsigned attr;
    if ((r = stat_path(&g, &sb, &attr))) return ER(-r, 0);
    if (isdir) return OK((attr & ATTR_DIR) ? 1 : 0);
    p8(out, (uint8_t)attr);
    return OK(1);
}

static res_t op_setattr(uint32_t p)                      /* 0x08 */
{
    gpath_t g;
    unsigned want = *(volatile uint8_t *)(uintptr_t)(p + 12);
    int r = g_path(g32(p + 4), g32(p + 8), &g, false);
    if (r) return ER(-r, 0);
    int d;
    char last[NAME_MAX + 1];
    if ((r = walk(g.rel, &d, last, sizeof last))) return ER(-r, 0);
    int e = 0;
    struct stat sb;
    if (!*last) e = E_ACCES;
    else if (fstatat(d, last, &sb, AT_SYMLINK_NOFOLLOW)) e = map_errno(errno);
    else if (fs.vfat) {
        int fd = openat(d, last, O_RDONLY | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK);
        uint32_t v = (want & (ATTR_RO | ATTR_HIDDEN | ATTR_SYS | ATTR_ARCH)) | (S_ISDIR(sb.st_mode) ? ATTR_DIR : 0);
        if (fd < 0 || ioctl(fd, FAT_IOCTL_SET_ATTRIBUTES, &v)) e = map_errno(errno);
        if (fd >= 0) close(fd);
    } else {
        mode_t m = sb.st_mode & 07777;
        m = (want & ATTR_RO) ? (m & ~0222u) : (m | 0200u);
        if (fchmodat(d, last, m, 0)) e = map_errno(errno);
    }
    if (d != fs.root) close(d);
    return e ? ER(e, 0) : OK(1);
}

static res_t op_truncate(uint32_t p)                     /* 0x0E truncate / 0x0F setfilesize (handle, size) */
{
    int h = (int16_t)g16(p + 4), fd = fd_of(h);
    if (fd < 0) return ER(E_BADF, 0);
    if (!(fs.f[h].flags & 3)) return ER(E_BADF, 0);
    if (ftruncate(fd, (off_t)g32(p + 8))) return ER(map_errno(errno), 0);
    fs.f[h].wrote = true;
    return OK(1);
}

static res_t op_settime(uint32_t p)                      /* 0x16: handle, u16 date (+6), u16 time (+8) */
{
    int h = (int16_t)g16(p + 4), fd = fd_of(h);
    uint16_t date = g16(p + 6), tm = g16(p + 8);
    if (date == 0xFFFF) return ER(E_INVAL, 0);
    if (fd < 0 || !(fs.f[h].flags & 3)) return ER(E_BADF, 0);
    struct timespec ts[2] = { { 0, UTIME_OMIT }, { dos_to_time(date, tm), 0 } };
    if (futimens(fd, ts)) return ER(map_errno(errno), 0);
    fs.f[h].wrote = false;                                /* keep this time at close */
    return OK(1);
}

static res_t op_fflush(uint32_t p)
{
    int fd = fd_of((int16_t)g16(p + 4));
    if (fd < 0) return ER(E_BADF, 0);
    fdatasync(fd);
    return OK(1);
}

/* free bytes -> the u32 the firmware gets.  Callers compare it as a SIGNED int (the camera closes at once when
 * "Save to: MultiMediaCard" sees 0xFFFFFFFF = -1: a 162 GB-free host folder, 2026-12-11), so the value saturates at
 * 0x7FFFFFFF.  SDHC v1.5 (patch): above that the value is in 16-byte units (*big = 1), i.e. up to ~32 GB exact. */
uint32_t mmc_fs_free_value(uint64_t b, bool patch, bool *big)
{
    *big = patch && b > 0x7FFFFFFFull;
    if (*big) b >>= 4;
    return b > 0x7FFFFFFFull ? 0x7FFFFFFFu : (uint32_t)b;
}

static res_t op_free(void)                               /* 0x11: free bytes (SDHC v1.5: /16 above 2 GB + flag) */
{
    struct statvfs v;
    if (fstatvfs(fs.root, &v)) return ER(map_errno(errno), 0xFFFFFFFFu);
    uint64_t b = (uint64_t)v.f_bavail * v.f_frsize;
    bool patch = mem_readable(SDHC_FREE_BL, 4) && g32(SDHC_FREE_BL) == 0xEB3A0878u && mem_writable(SDHC_FREE_FLAG, 1);
    bool big;
    uint32_t r = mmc_fs_free_value(b, patch, &big);
    if (patch) p8(SDHC_FREE_FLAG, big);
    return OK(r);
}

/* ---- FindFirst / FindNext / FindClose ---- */
static int find_slot(uint32_t de)
{
    if (!mem_readable(de + 0x13C, 4)) return -1;
    uint32_t t = g32(de + 0x13C);
    if ((t & 0xFFFF0000u) != FIND_TOKEN) return -1;
    unsigned i = t & 0xFFFF;
    return i < NFIND && fs.fi[i].d && fs.fi[i].de == de ? (int)i : -1;
}
static void find_free(int i)
{
    if (fs.fi[i].d) closedir(fs.fi[i].d);
    fs.fi[i].d = NULL;
    fs.fi[i].de = 0;
}

/* next matching entry into DE: 1 found, 0 none */
static int find_next(int i)
{
    uint32_t de = fs.fi[i].de;
    struct dirent *e;
    uint16_t nw[WMAX * 2];
    int dfd = dirfd(fs.fi[i].d);
    while ((e = readdir(fs.fi[i].d))) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, "..")) continue;
        int nn = utf8_to_u16(e->d_name, strlen(e->d_name), nw, WMAX * 2);
        if (nn <= 0 || !match_pat(fs.fi[i].pat, fs.fi[i].plen, nw, nn)) continue;
        if (de_fill(de, i, dfd, e->d_name, nw, nn)) { fs.fi[i].last = ++fs.seq; return 1; }
    }
    return 0;
}

static res_t op_findfirst(uint32_t p)
{
    uint32_t de = g32(p + 4);
    if (!de || !mem_writable(de, 0x344)) return ER(E_INVAL, 0);
    p16(de + 0x32, (uint16_t)drive_no());
    p32(de + 0x13C, 0);
    /* FUN_a0550b58 makes the two WSHDRs itself (FUN_a05009f4): folder +0 -> body +0x140, name +0x14 -> body +0x242 */
    for (int k = 0; k < 2; k++) {
        uint32_t ws = de + 0x14 * k, body = de + (k ? 0x242 : 0x140);
        p32(ws, body); p32(ws + 4, 0); p32(ws + 8, 0); p16(ws + 0x10, 0x81);
        p16(body, 0);
    }
    gpath_t g;
    int r = g_path(g32(p + 8), g32(p + 12), &g, true);
    if (r) return ER(-r, 0);
    int i = 0;
    for (int k = 0; k < NFIND; k++) if (!fs.fi[k].d) { i = k; goto got; }
    for (int k = 1; k < NFIND; k++) if (fs.fi[k].last < fs.fi[i].last) i = k;   /* all busy: drop the oldest */
    LOGW("mmcfs", "FindFirst: %d searches open, the oldest is dropped (FindClose missing?)", NFIND);
    find_free(i);
got:;
    int ls = -1;
    for (int k = 0; k < g.n; k++) if (g.w[k] == '\\') ls = k;
    if (ls < 0 || ls == g.n - 1) return ER(E_NOENT, 0);   /* "4:" / "4:\" without a name: nothing */
    fs.fi[i].plen = g.n - ls - 1;
    memcpy(fs.fi[i].pat, g.w + ls + 1, fs.fi[i].plen * 2);
    fs.fi[i].flen = ls;                                   /* "4:" for the root, else "4:\dir" */
    memcpy(fs.fi[i].folder, g.w, ls * 2);
    fs.fi[i].uni = g32(p + 12) != 0;
    char dir[sizeof g.rel];
    snprintf(dir, sizeof dir, "%s", g.rel);
    char *sl = strrchr(dir, '/');
    if (sl) *sl = 0; else dir[0] = 0;
    int d = fs.root;
    if (dir[0]) {
        char tmp[sizeof dir + 4], last[NAME_MAX + 1];
        snprintf(tmp, sizeof tmp, "%s/x", dir);
        if ((r = walk(tmp, &d, last, sizeof last))) return ER(-r, 0);
    }
    int fd = openat(d, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (d != fs.root) close(d);
    if (fd < 0) return ER(map_errno(errno), 0);
    fs.fi[i].d = fdopendir(fd);
    if (!fs.fi[i].d) { close(fd); return ER(E_OTHER, 0); }
    fs.fi[i].de = de;
    if (!find_next(i)) { find_free(i); return OK(0); }  /* nothing: no handle, error 0 */
    p32(de + 0x13C, FIND_TOKEN | (uint32_t)i);
    slot_add(0x20, +1);
    return OK(1);
}

static res_t op_findnext(uint32_t p)
{
    uint32_t de = g32(p + 4);
    int i = de ? find_slot(de) : -1;
    if (i < 0) return ER(E_INVAL, 0);
    return OK((uint32_t)find_next(i));
}

static res_t op_findclose(uint32_t p)
{
    uint32_t de = g32(p + 4);
    int i = de ? find_slot(de) : -1;
    if (i < 0) return ER(E_INVAL, 0);
    find_free(i);
    p32(de + 0x13C, 0);
    slot_add(0x20, -1);
    return OK(0);
}

static const char *const op_name[0x21] = {
    "mkdir", "rmdir", "findfirst", "findnext", "findclose", "open", "close", "move", "setattr", "stat", "fstat",
    "unlink", "read16", "read", "truncate", "setsize", "lseek", "free", "isdir", "fflush", "format", "getattr",
    "settime", "mount", "unmount", "chkdsk", "write16", "write", "threshold", "media", "info", "total", "wprot" };

/* 1 = handled (reply filled), 0 = native */
static bool fs_op(unsigned op)
{
    return op <= 0x16 || op == 0x19 || op == 0x1A || op == 0x1B;
}

static res_t run_op(unsigned op, uint32_t p)
{
    switch (op) {
    case 0x00: return op_mkdir_rmdir(p, true);
    case 0x01: return op_mkdir_rmdir(p, false);
    case 0x02: return op_findfirst(p);
    case 0x03: return op_findnext(p);
    case 0x04: return op_findclose(p);
    case 0x05: return op_open(p);
    case 0x06: return op_close(p);
    case 0x07: return op_move(p);
    case 0x08: return op_setattr(p);
    case 0x09: return op_stat(p);
    case 0x0A: return op_fstat(p);
    case 0x0B: return op_unlink(p);
    case 0x0C: return op_rw(p, false, true);
    case 0x0D: return op_rw(p, false, false);
    case 0x0E: case 0x0F: return op_truncate(p);
    case 0x10: return op_lseek(p);
    case 0x11: return op_free();
    case 0x12: return op_getattr(p, true);
    case 0x13: return op_fflush(p);
    case 0x14:
        LOGW("mmcfs", "format of 4:\\ refused (the card is a Linux vfat mount; EL71_MMC_FS=0 to format in EL71)");
        return ER(E_ACCES, 0);
    case 0x15: return op_getattr(p, false);
    case 0x16: return op_settime(p);
    case 0x19: return OK(1);                              /* check disk: Linux owns the FAT (fsck after giveback) */
    case 0x1A: return op_rw(p, true, true);
    case 0x1B: return op_rw(p, true, false);
    }
    return ER(E_OTHER, 0);
}

static void reply(uint32_t rp, uint32_t cookie, res_t r)
{
    if (!mem_writable(rp, 12)) return;
    p32(rp, cookie);
    p32(rp + 4, (uint16_t)r.err);
    p32(rp + 8, r.val);
    if (mem_writable(FS_ERRNO, 4)) p32(FS_ERRNO, (uint32_t)r.err);
}

static void do_op(unsigned op, uint32_t p, uint32_t rp)
{
    last_path[0] = 0;
    res_t r = run_op(op, p);
    reply(rp, g32(p), r);
    fs.n_op[op]++;
    if (fs.log || (r.err && r.err != E_NOENT && log_once(0x4D46530000000000ull | op << 16 | (unsigned)r.err)))
        LOGI("mmcfs", "%s %s -> err %#x val %#x", op_name[op], last_path, r.err, r.val);
}

int mmc_fs_test_op(unsigned op, uint32_t payload, uint32_t rp)
{
    if (!fs.on || op > 0x20 || !fs_op(op)) return 0;
    do_op(op, payload, rp);
    return 1;
}

/* ---------------------------------------------------------------- HLE stubs */
static void replay_disp(cpu_regs_t *r)
{
    uint32_t regs[8] = { r->r[4], r->r[5], r->r[6], r->r[7], r->r[8], r->r[10], r->r[11], r->r[14] };
    uint32_t sp = r->r[13] - 32;
    memcpy((void *)(uintptr_t)sp, regs, 32);
    r->r[13] = sp - 0x560;
    r->r[15] = DISP_ENTRY + 8;
}

static void hle_disp(cpu_regs_t *r)
{
    if (!fs.on) { replay_disp(r); return; }
    uint32_t mp = r->r[0], rp = r->r[1];
    uint32_t m = mem_readable(mp, 4) ? g32(mp) : 0;
    if (!m || !mem_readable(m, 0x1C)) { replay_disp(r); return; }
    unsigned op = g16(m + 0x10);
    uint32_t p = g16(m + 0x14) ? m + 0x18 : 0;
    if (op > 0x20 || !fs_op(op) || !p) { fs.cont.tried = false; replay_disp(r); return; }
    if (mem_readable(SLOT0, 0x28) && !g32(SLOT0 + 0x18)) {
        if (!fs.cont.tried) {                             /* lazy mount: FUN_a04d98fc(0), then here again */
            fs.cont.r0 = r->r[0];
            fs.cont.r1 = r->r[1];
            fs.cont.lr = r->r[14];
            fs.cont.tried = true;
            r->r[0] = 0;
            r->r[14] = hle_slot_addr(CONT_SLOT);
            r->r[15] = SLOT_MOUNT_FN;
            r->cpsr &= ~CPSR_T;
            return;
        }
        fs.cont.tried = false;
        if (!g32(SLOT0 + 0x18)) {
            reply(rp, mem_readable(p, 4) ? g32(p) : 0, ER(E_NOPATH, op == 5 || op == 6 || op == 9 || op == 10 ||
                                                         op == 0x0C || op == 0x1A ? 0xFFFF :
                                                         op == 0x0D || op == 0x1B || op == 0x10 || op == 0x11 ?
                                                         0xFFFFFFFFu : 0));
            r->r[0] = 1;
            return;
        }
    }
    fs.cont.tried = false;
    if (!mem_readable(p, 0x14) || !mem_writable(rp, 12)) { replay_disp(r); return; }
    do_op(op, p, rp);
    r->r[0] = 1;
}

static void hle_cont(cpu_regs_t *r)
{
    r->r[0] = fs.cont.r0;
    r->r[1] = fs.cont.r1;
    r->r[14] = fs.cont.lr;
    r->r[15] = DISP_ENTRY;
    r->cpsr &= ~CPSR_T;
}

/* FAT library mount / clean unmount / abort: no-ops in FS mode (r0 = 0 ok), else the original code */
static void replay_push(cpu_regs_t *r, uint32_t entry, bool six)
{
    uint32_t regs[6];
    int n;
    if (six) { regs[0] = r->r[2]; regs[1] = r->r[3]; regs[2] = r->r[4]; regs[3] = r->r[5]; regs[4] = r->r[6]; regs[5] = r->r[14]; n = 6; }
    else { regs[0] = r->r[3]; regs[1] = r->r[4]; regs[2] = r->r[5]; regs[3] = r->r[14]; n = 4; }
    uint32_t sp = r->r[13] - 4 * n;
    memcpy((void *)(uintptr_t)sp, regs, 4 * n);
    r->r[13] = sp;
    if (six) r->r[6] = r->r[0]; else r->r[5] = r->r[0];
    r->r[15] = entry + 8;
}

static void close_all(void)
{
    for (int h = 0; h < NFD; h++) fclose_h(h);
    for (int i = 0; i < NFIND; i++) find_free(i);
}

static void hle_fat_mount(cpu_regs_t *r)
{
    if (!fs.on) { replay_push(r, FAT_MOUNT, true); return; }
    LOGI("mmcfs", "4:\\ mounted by the firmware (FAT library bypassed: %s)", fs.desc);
    r->r[0] = 0;
}
static void hle_fat_umount(cpu_regs_t *r)
{
    if (!fs.on) { replay_push(r, FAT_UMOUNT, false); return; }
    close_all();
    if (fs.root >= 0) syncfs(fs.root);
    LOGI("mmcfs", "4:\\ unmounted by the firmware (synced)");
    r->r[0] = 0;
}
static void hle_fat_abort(cpu_regs_t *r)
{
    if (!fs.on) { replay_push(r, FAT_ABORT, false); return; }
    close_all();
    LOGW("mmcfs", "4:\\ forced unmount (card removed?): files closed");
    r->r[0] = 0;
}

HLE_STUB("mmc_fs_disp", hle_disp, 0);
HLE_STUB("mmc_fs_fatmount", hle_fat_mount, 0);
HLE_STUB("mmc_fs_fatumount", hle_fat_umount, 0);
HLE_STUB("mmc_fs_fatabort", hle_fat_abort, 0);

/* ---------------------------------------------------------------- Linux side */
#define MNT_DIR "/data/local/tmp/el71-sdfs"

static void hput(int fd, const char *s) { if (write(fd, s, strlen(s)) < 0) { /* parent reads a short report */ } }

static void helper_main(int cmd, int rep, const char *dev)
{
    char l[160], part[160], node[64] = "", mnt[64];
    signal(SIGINT, SIG_IGN);
    signal(SIGTERM, SIG_IGN);
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
    prctl(PR_SET_NAME, "el71-sdfs", 0, 0, 0);
    if (unshare(CLONE_NEWNS) || mount(NULL, "/", NULL, MS_REC | MS_PRIVATE, NULL)) {
        snprintf(l, sizeof l, "E ns %d\n", errno); hput(rep, l); _exit(1);
    }
    int lfd = -1;
    struct stat sb;
    snprintf(part, sizeof part, "%sp1", dev);
    if (stat(dev, &sb) || !S_ISBLK(sb.st_mode) || stat(part, &sb) || !S_ISBLK(sb.st_mode)) {
        uint64_t off = 0, size = 0;
        int e = mmc_part_find(dev, &off, &size);
        if (!e) e = mmc_loop_attach(dev, off, size, node, sizeof node, &lfd);
        if (e) { snprintf(l, sizeof l, "E part %d\n", -e); hput(rep, l); _exit(1); }
        snprintf(part, sizeof part, "%s", node);
    }
    snprintf(mnt, sizeof mnt, MNT_DIR "-%d", (int)getpid());
    mkdir(mnt, 0700);
    static const char *const opts[] = { "utf8=1,shortname=mixed,tz=UTC,errors=remount-ro",
                                        "utf8=1,shortname=mixed,errors=remount-ro", "" };
    int rc = -1;
    for (unsigned i = 0; i < 3 && rc; i++)
        rc = mount(part, mnt, "vfat", MS_NOSUID | MS_NODEV | MS_NOEXEC | MS_NOATIME, opts[i]);
    if (lfd >= 0) { close(lfd); unlink(node); }           /* autoclear: the loop goes with the umount */
    if (rc) { snprintf(l, sizeof l, "E mount %d\n", errno); hput(rep, l); rmdir(mnt); _exit(1); }
    snprintf(l, sizeof l, "M %s %s\n", mnt, part);
    hput(rep, l);
    char c;
    while (read(cmd, &c, 1) > 0) { }                      /* until the runner closes the pipe (exit or death) */
    sync();
    int e = 0;
    for (int i = 0; i < 50; i++) {
        if (!umount(mnt)) { e = 0; break; }
        e = errno;
        usleep(100000);
    }
    if (e) { umount2(mnt, MNT_DETACH); sync(); }
    rmdir(mnt);
    snprintf(l, sizeof l, "U %d\n", e);
    hput(rep, l);
    _exit(0);
}

static int helper_start(const char *dev)
{
    int c[2], r[2];
    if (pipe2(c, O_CLOEXEC)) return -errno;
    if (pipe2(r, O_CLOEXEC)) { close(c[0]); close(c[1]); return -errno; }
    pid_t pid = fork();
    if (pid < 0) { int e = errno; close(c[0]); close(c[1]); close(r[0]); close(r[1]); return -e; }
    if (pid == 0) {
        close(c[1]);
        close(r[0]);
        for (int fd = 3; fd < 1024; fd++) if (fd != c[0] && fd != r[1]) close(fd);  /* no card fds held */
        helper_main(c[0], r[1], dev);
    }
    close(c[0]);
    close(r[1]);
    char l[256];
    size_t n = 0;
    while (n < sizeof l - 1) {
        ssize_t k = read(r[0], l + n, 1);
        if (k < 0 && errno == EINTR) continue;
        if (k <= 0 || l[n] == '\n') break;
        n++;
    }
    l[n] = 0;
    char mnt[160], part[160];
    if (sscanf(l, "M %159s %159s", mnt, part) != 2) {
        LOGE("mmcfs", "card %s: mount helper: %s", dev, n ? l : "died");
        close(c[1]); close(r[0]);
        waitpid(pid, NULL, 0);
        return -EIO;
    }
    char root[256];
    snprintf(root, sizeof root, "/proc/%d/root%s", (int)pid, mnt);
    int fd = open(root, O_PATH | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) {
        int e = errno;
        LOGE("mmcfs", "card %s: %s: %s", dev, root, strerror(e));
        close(c[1]);
        char t[64];
        if (read(r[0], t, sizeof t) < 0) { }
        close(r[0]);
        waitpid(pid, NULL, 0);
        return -e;
    }
    fs.root = fd;
    fs.helper = pid;
    fs.hpipe = c[1];
    fs.hrep = r[0];
    fs.vfat = true;
    snprintf(fs.desc, sizeof fs.desc, "vfat %s (helper %d, %s)", part, (int)pid, mnt);
    return 0;
}

int mmc_fs_start(const char *path, int is_dir, int is_blk)
{
    (void)is_blk;
    const char *e = getenv("EL71_MMC_FS");
    fs.log = getenv("EL71_MMC_FS_LOG") && *getenv("EL71_MMC_FS_LOG") == '1';
    bool want = is_dir || (e && *e ? *e != '0' : MMC_FS_DEFAULT);
    if (!want) return -EPERM;
    if (fs.on) mmc_fs_stop();
    int r;
    if (is_dir) {
        int fd = open(path, O_PATH | O_DIRECTORY | O_CLOEXEC);
        if (fd < 0) { r = -errno; LOGE("mmcfs", "%s: %s", path, strerror(-r)); return r; }
        fs.root = fd;
        fs.helper = 0;
        int t = open(path, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        uint32_t v;
        fs.vfat = t >= 0 && !ioctl(t, FAT_IOCTL_GET_ATTRIBUTES, &v);
        if (t >= 0) close(t);
        snprintf(fs.desc, sizeof fs.desc, "folder %s%s", path, fs.vfat ? " (vfat)" : "");
    } else if ((r = helper_start(path))) return r;
    fs.on = 1;
    memset(fs.f, 0, sizeof fs.f);
    LOGI("mmcfs", "drive 4:\\ = Linux files: %s (firmware FAT library bypassed; EL71_MMC_FS=0 = native card driver)", fs.desc);
    return 0;
}

static void cont_bind(void)
{
    static bool bound;
    if (!bound) { bound = true; hle_bind_fn(CONT_SLOT, (void *)hle_cont, 0, "<mmc_fs lazy mount return>"); }
}

void mmc_fs_stop(void)
{
    if (!fs.on) return;
    close_all();
    if (fs.root >= 0) { syncfs(fs.root); close(fs.root); }
    fs.root = -1;
    fs.on = 0;
    if (fs.helper > 0) {
        close(fs.hpipe);
        char l[64] = "";
        ssize_t k;
        size_t n = 0;
        while (n < sizeof l - 1 && ((k = read(fs.hrep, l + n, sizeof l - 1 - n)) > 0 || (k < 0 && errno == EINTR)))
            if (k > 0) n += (size_t)k;
        l[n] = 0;
        int st;
        while (waitpid(fs.helper, &st, 0) < 0 && errno == EINTR) { }
        close(fs.hrep);
        int ue = -1;
        sscanf(l, "U %d", &ue);
        if (ue) LOGE("mmcfs", "card unmount: %s", ue < 0 ? "helper gave no report" : strerror(ue));
        else LOGI("mmcfs", "card synced and unmounted");
        fs.helper = 0;
    }
    uint64_t tot = 0;
    for (int i = 0; i <= 0x20; i++) tot += fs.n_op[i];
    LOGI("mmcfs", "%llu operations (open %llu, read %llu, write %llu, findfirst %llu), %llu KB read, %llu KB written",
         (unsigned long long)tot, (unsigned long long)fs.n_op[5],
         (unsigned long long)(fs.n_op[0xC] + fs.n_op[0xD]), (unsigned long long)(fs.n_op[0x1A] + fs.n_op[0x1B]),
         (unsigned long long)fs.n_op[2], (unsigned long long)(fs.b_rd >> 10), (unsigned long long)(fs.b_wr >> 10));
}

int mmc_fs_test_attach(const char *dir)
{
    if (!dir) { mmc_fs_stop(); return 0; }
    cont_bind();
    return mmc_fs_start(dir, 1, 0);
}

static int fs_init(void) { cont_bind(); return 0; }
static void fs_fini(void) { mmc_fs_stop(); }
EL71_DEVICE(mmc_fs, .init = fs_init, .fini = fs_fini, .prio = 30);

/* ---------------------------------------------------------------- partition helpers (mmc.h; moved here from
 * rsvc_ovl.c 2026-12-11 with the overlay's card-copy code gone) */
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
