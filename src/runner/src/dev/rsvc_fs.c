/* dev/rsvc_fs.c — runner services, fast files (rsvc_proto.h 0x300..0x309).
 *
 * Where: a host folder, NOT the EL71 card.  The card is a FAT16 image (--mmc FILE) that the firmware has mounted:
 * its FAT, directory and data caches live in firmware RAM and are written back whenever the firmware likes.  Any
 * second writer (even a careful one) races those caches and corrupts the FAT; a read-only reader of the image sees
 * half-written clusters and stale directories.  So the firmware stays the ONLY user of mmc.img, and ELFs get a
 * separate folder reachable only through this API: EL71_ELFDATA, else "elfdata" next to the card image
 * (/data/local/el71n/elfdata on the phone).  Created on the first call that needs it (mode 0700).
 *
 * Sandbox: every path is resolved component by component from an O_PATH fd of the root with openat(O_NOFOLLOW):
 * no "..", ".", empty or over-long parts, no symlinks (a planted link cannot lead out), only regular files and
 * folders are opened.  At most RSVC_FS_MAX open files (host fds; all closed at runner exit).  Writes are refused
 * with -ENOSPC while the host file system has less than 64 MB free (checked every 1 MB written). */
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <unistd.h>
#include "log.h"
#include "mmc.h"
#include "rsvc.h"

#define RSVC_FS_MAX 16
#define MAX_DEPTH 16
#define MIN_FREE (64ull << 20)

static struct {
    bool tried;
    int root;                           /* O_PATH|O_DIRECTORY fd of the root, -1 = none */
    char path[PATH_MAX];
    int fd[RSVC_FS_MAX];                /* host fd + 1 (0 = free) */
    uint64_t opens, rbytes, wbytes, since_check;
} fs = { .root = -1 };

unsigned rsvc_fs_max(void) { return RSVC_FS_MAX; }

static const char *root_path(void)
{
    if (fs.path[0]) return fs.path;
    const char *e = getenv("EL71_ELFDATA");
    if (e && *e) snprintf(fs.path, sizeof fs.path, "%s", e);
    else if (mmc_opt_path && *mmc_opt_path) {
        const char *sl = strrchr(mmc_opt_path, '/');
        if (sl) snprintf(fs.path, sizeof fs.path, "%.*selfdata", (int)(sl - mmc_opt_path + 1), mmc_opt_path);
        else snprintf(fs.path, sizeof fs.path, "elfdata");
    }
    return fs.path;
}

bool rsvc_fs_available(void) { return root_path()[0] != 0; }

static int open_root(void)
{
    if (fs.root >= 0) return 0;
    const char *p = root_path();
    if (!*p) return -RSVC_ENOSYS;
    if (mkdir(p, 0700) && errno != EEXIST) {
        if (!fs.tried) LOGW("rsvc", "files: cannot create %s: %s", p, strerror(errno));
        fs.tried = true;
        return -RSVC_EIO;
    }
    fs.root = open(p, O_PATH | O_DIRECTORY | O_CLOEXEC);
    if (fs.root < 0) {
        if (!fs.tried) LOGW("rsvc", "files: %s: %s", p, strerror(errno));
        fs.tried = true;
        return -RSVC_EIO;
    }
    LOGI("rsvc", "files: ELF folder %s", p);
    return 0;
}

/* split a guest path into a parent dir fd (caller closes if != fs.root) + last name.  "" = the root itself (name ""). */
static int resolve(uint32_t gpath, int *dirfd, char *name)
{
    char p[256];
    int rc = rsvc_str(gpath, p, sizeof p);
    if (rc) return rc;
    if ((rc = open_root())) return rc;
    char *comp[MAX_DEPTH + 1];
    int n = 0;
    for (char *s = p; *s; s++) if (*s == '\\') *s = '/';
    char *save = NULL;
    for (char *t = strtok_r(p, "/", &save); t; t = strtok_r(NULL, "/", &save)) {
        if (n > MAX_DEPTH) return -RSVC_ENAMETOOLONG;
        if (!strcmp(t, ".") || !strcmp(t, "..")) return -RSVC_EINVAL;
        for (const unsigned char *c = (const unsigned char *)t; *c; c++) if (*c < 0x20 || *c == ':') return -RSVC_EINVAL;
        comp[n++] = t;
    }
    /* "a//b" and a leading / are tolerated (strtok), the parts themselves are checked above */
    int d = fs.root;
    for (int i = 0; i + 1 < n; i++) {
        int nd = openat(d, comp[i], O_PATH | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        int e = errno;
        if (d != fs.root) close(d);
        if (nd < 0) return e == ENOENT ? -RSVC_ENOENT : e == ENOTDIR || e == ELOOP ? -RSVC_ENOTDIR : -RSVC_EACCES;
        d = nd;
    }
    snprintf(name, 256, "%s", n ? comp[n - 1] : "");
    *dirfd = d;
    return 0;
}

static int32_t err(int e)
{
    switch (e) {
    case ENOENT: return -RSVC_ENOENT;
    case EEXIST: return -RSVC_EEXIST;
    case ENOTDIR: case ELOOP: return -RSVC_ENOTDIR;
    case EISDIR: return -RSVC_EISDIR;
    case ENOSPC: case EDQUOT: return -RSVC_ENOSPC;
    case ENOTEMPTY: return -RSVC_ENOTEMPTY;
    case EINVAL: return -RSVC_EINVAL;
    case EMFILE: case ENFILE: return -RSVC_EMFILE;
    case EACCES: case EPERM: case EROFS: return -RSVC_EACCES;
    case ENAMETOOLONG: return -RSVC_ENAMETOOLONG;
    default: return -RSVC_EIO;
    }
}

static void fill_stat(const struct stat *st, rsvc_stat_t *o)
{
    o->size_lo = (uint32_t)(uint64_t)st->st_size;
    o->size_hi = (uint32_t)((uint64_t)st->st_size >> 32);
    o->mtime = (uint32_t)st->st_mtime;
    o->is_dir = S_ISDIR(st->st_mode) ? 1 : 0;
}

static int hfd(uint32_t fd) { return fd < RSVC_FS_MAX && fs.fd[fd] ? fs.fd[fd] - 1 : -1; }

static int32_t f_open(uint32_t gpath, uint32_t flags)
{
    if (flags & ~(uint32_t)(RSVC_O_WRONLY | RSVC_O_RDWR | RSVC_O_CREAT | RSVC_O_EXCL | RSVC_O_TRUNC | RSVC_O_APPEND) ||
        (flags & 3) == 3)
        return -RSVC_EINVAL;
    int slot = -1;
    for (int i = 0; i < RSVC_FS_MAX; i++) if (!fs.fd[i]) { slot = i; break; }
    if (slot < 0) return -RSVC_EMFILE;
    int d;
    char name[256];
    int rc = resolve(gpath, &d, name);
    if (rc) return rc;
    if (!name[0]) return -RSVC_EISDIR;
    int hf = (flags & 3) == RSVC_O_RDWR ? O_RDWR : (flags & 3) == RSVC_O_WRONLY ? O_WRONLY : O_RDONLY;
    if (flags & RSVC_O_CREAT) hf |= O_CREAT;
    if (flags & RSVC_O_EXCL) hf |= O_EXCL;
    if (flags & RSVC_O_TRUNC) hf |= O_TRUNC;
    if (flags & RSVC_O_APPEND) hf |= O_APPEND;
    /* O_NONBLOCK: a FIFO planted in the folder must not hang thread F; cleared below for the regular file */
    int f = openat(d, name, hf | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK | O_LARGEFILE, 0644);
    int e = errno;
    if (d != fs.root) close(d);
    if (f < 0) return err(e);
    struct stat st;
    if (fstat(f, &st) || !S_ISREG(st.st_mode)) { close(f); return S_ISDIR(st.st_mode) ? -RSVC_EISDIR : -RSVC_EACCES; }
    fcntl(f, F_SETFL, fcntl(f, F_GETFL) & ~O_NONBLOCK);
    fs.fd[slot] = f + 1;
    fs.opens++;
    return slot;
}

static int32_t f_rw(bool wr, uint32_t fd, uint32_t buf, uint32_t len)
{
    int f = hfd(fd);
    if (f < 0) return -RSVC_EBADF;
    if (len > 0x7FFFFFFFu) len = 0x7FFFFFFFu;
    if (wr ? !rsvc_rd(buf, len) : !rsvc_wr(buf, len)) return -RSVC_EFAULT;
    if (wr) {
        if (fs.since_check + len >= (1u << 20) || !fs.since_check) {
            struct statfs sf;
            if (!fstatfs(f, &sf) && (uint64_t)sf.f_bavail * sf.f_bsize < MIN_FREE) return -RSVC_ENOSPC;
            fs.since_check = 1;
        }
        fs.since_check += len;
    }
    ssize_t n;
    do n = wr ? write(f, (const void *)(uintptr_t)buf, len) : read(f, (void *)(uintptr_t)buf, len);
    while (n < 0 && errno == EINTR);
    if (n < 0) return err(errno);
    if (wr) fs.wbytes += n; else fs.rbytes += n;
    return (int32_t)n;
}

static int32_t f_seek(uint32_t fd, int32_t off, uint32_t whence)
{
    int f = hfd(fd);
    if (f < 0) return -RSVC_EBADF;
    if (whence > RSVC_SEEK_END) return -RSVC_EINVAL;
    off64_t p = lseek64(f, off, whence == RSVC_SEEK_SET ? SEEK_SET : whence == RSVC_SEEK_CUR ? SEEK_CUR : SEEK_END);
    if (p < 0) return err(errno);
    if (p > 0x7FFFFFFF) return -RSVC_EINVAL;      /* position does not fit the int32 answer (file still usable) */
    return (int32_t)p;
}

static int32_t f_stat(uint32_t gpath, uint32_t out)
{
    if (!rsvc_wr(out, sizeof(rsvc_stat_t))) return -RSVC_EFAULT;
    int d;
    char name[256];
    int rc = resolve(gpath, &d, name);
    if (rc) return rc;
    struct stat st;
    rc = fstatat(d, name[0] ? name : ".", &st, AT_SYMLINK_NOFOLLOW) ? err(errno) : 0;
    if (d != fs.root) close(d);
    if (!rc && !S_ISREG(st.st_mode) && !S_ISDIR(st.st_mode)) rc = -RSVC_ENOENT;   /* links, FIFOs: invisible */
    if (!rc) fill_stat(&st, (rsvc_stat_t *)(uintptr_t)out);
    return rc;
}

static int32_t f_fstat(uint32_t fd, uint32_t out)
{
    int f = hfd(fd);
    if (f < 0) return -RSVC_EBADF;
    if (!rsvc_wr(out, sizeof(rsvc_stat_t))) return -RSVC_EFAULT;
    struct stat st;
    if (fstat(f, &st)) return err(errno);
    fill_stat(&st, (rsvc_stat_t *)(uintptr_t)out);
    return 0;
}

static int32_t f_mkdir_unlink(bool mk, uint32_t gpath)
{
    int d;
    char name[256];
    int rc = resolve(gpath, &d, name);
    if (rc) return rc;
    if (!name[0]) rc = mk ? -RSVC_EEXIST : -RSVC_EACCES;
    else if (mk) rc = mkdirat(d, name, 0700) ? err(errno) : 0;
    else {
        struct stat st;
        if (fstatat(d, name, &st, AT_SYMLINK_NOFOLLOW)) rc = err(errno);
        else rc = unlinkat(d, name, S_ISDIR(st.st_mode) ? AT_REMOVEDIR : 0) ? err(errno) : 0;
    }
    if (d != fs.root) close(d);
    return rc;
}

static int32_t f_readdir(uint32_t gpath, uint32_t index, uint32_t out)
{
    if (!rsvc_wr(out, sizeof(rsvc_dirent_t))) return -RSVC_EFAULT;
    int d;
    char name[256];
    int rc = resolve(gpath, &d, name);
    if (rc) return rc;
    int dfd = openat(d, name[0] ? name : ".", O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    int e = errno;
    if (d != fs.root) close(d);
    if (dfd < 0) return err(e);
    DIR *dir = fdopendir(dfd);
    if (!dir) { close(dfd); return -RSVC_EIO; }
    rc = -RSVC_ENOENT;
    uint32_t i = 0;
    for (struct dirent *de; (de = readdir(dir));) {
        if (!strcmp(de->d_name, ".") || !strcmp(de->d_name, "..") || strlen(de->d_name) >= 128) continue;
        struct stat st;
        if (fstatat(dirfd(dir), de->d_name, &st, AT_SYMLINK_NOFOLLOW) || (!S_ISREG(st.st_mode) && !S_ISDIR(st.st_mode)))
            continue;
        if (i++ != index) continue;
        rsvc_dirent_t *o = (rsvc_dirent_t *)(uintptr_t)out;
        fill_stat(&st, &o->st);
        memset(o->name, 0, sizeof o->name);
        memcpy(o->name, de->d_name, strlen(de->d_name));
        rc = 0;
        break;
    }
    closedir(dir);
    return rc;
}

void rsvc_fs_call(cpu_regs_t *r)
{
    uint32_t op = r->r[0], a1 = r->r[1], a2 = r->r[2], a3 = r->r[3];
    int32_t ret;
    if (!rsvc_fs_available()) { r->r[0] = (uint32_t)-RSVC_ENOSYS; return; }
    switch (op) {
    case RSVC_FILE_OPEN: ret = f_open(a1, a2); break;
    case RSVC_FILE_CLOSE: {
        int f = hfd(a1);
        if (f < 0) { ret = -RSVC_EBADF; break; }
        fs.fd[a1] = 0;
        ret = close(f) ? -RSVC_EIO : 0;
        break;
    }
    case RSVC_FILE_READ: ret = f_rw(false, a1, a2, a3); break;
    case RSVC_FILE_WRITE: ret = f_rw(true, a1, a2, a3); break;
    case RSVC_FILE_SEEK: ret = f_seek(a1, (int32_t)a2, a3); break;
    case RSVC_FILE_STAT: ret = f_stat(a1, a2); break;
    case RSVC_FILE_FSTAT: ret = f_fstat(a1, a2); break;
    case RSVC_FILE_MKDIR: ret = f_mkdir_unlink(true, a1); break;
    case RSVC_FILE_UNLINK: ret = f_mkdir_unlink(false, a1); break;
    case RSVC_FILE_READDIR: ret = f_readdir(a1, a2, a3); break;
    default: ret = -RSVC_ENOSYS;
    }
    r->r[0] = (uint32_t)ret;
}

void rsvc_fs_fini(void)
{
    int open_n = 0;
    for (int i = 0; i < RSVC_FS_MAX; i++) if (fs.fd[i]) { close(fs.fd[i] - 1); fs.fd[i] = 0; open_n++; }
    if (fs.opens)
        LOGI("rsvc", "files: %llu opens, %llu KB read, %llu KB written, %d left open at exit", (unsigned long long)fs.opens,
             (unsigned long long)(fs.rbytes >> 10), (unsigned long long)(fs.wbytes >> 10), open_n);
}
