/* rsvc_proto.h — "runner services": host-side services of the el71-native runner (Nokia 2780) for EL71 ELFs.
 * Shared by the runner (src/dev/rsvc*.c) and the ELFs (keep a copy, identical).  No pointers to host memory ever
 * cross this interface: every pointer below is an ELF (guest) address, checked by the runner.
 *
 * ELF <-> runner: ONE swilib entry, RSVC_SWI (0x3F9, empty in the EL71 sw45 library and in swi.blib; the SDK only
 * has an NSG pattern for it, IsAnyOfAccessoriesConnected, which the EL71 library does not fill).  The runner points
 * that entry of ElfPack's RAM library table at its HLE slot (422) only while the entry is empty.
 * Probe once at start, as for the GPU (0x3F7) and PCM (0x3F8) entries:
 *
 *     extern const int __sys_switab_addres[] __attribute__((weak));
 *     uint32_t e = __sys_switab_addres ? (uint32_t)__sys_switab_addres[RSVC_SWI] : 0;
 *     if (e - RSVC_SLOT_LO < RSVC_SLOT_HI - RSVC_SLOT_LO) {          // inside the runner's HLE slot page
 *         rsvc = (rsvc_fn)e;
 *         rsvc_info_t inf = { .size = sizeof inf };
 *         if (rsvc(RSVC_PROBE, (uint32_t)&inf, 0, 0) >= 1) ... use inf.features (RSVC_F_*) ...
 *     }
 *     else: a real EL71 / an older runner -> normal firmware paths.
 *
 * Call: int32_t rsvc(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3) — synchronous, an HLE trap on the
 * firmware thread (no firmware code runs meanwhile, so every op is short or non-blocking).  Return value: >= 0 =
 * success (op-specific), < 0 = -errno with LINUX numbers (RSVC_E* below).  RSVC_CLOCK_MONO_US returns 64 bits in
 * r0:r1: declare it as uint64_t (*)(uint32_t op).
 * A guest pointer or length that is not wholly inside ELF-accessible RAM (A8000000..AFFFFFFF, mapped, writable
 * for outputs) gives -RSVC_EFAULT and nothing is written. */
#ifndef RSVC_PROTO_H
#define RSVC_PROTO_H
#include <stdint.h>

#define RSVC_SWI      0x3F9u
#define RSVC_SLOT_LO  0x0F000000u
#define RSVC_SLOT_HI  0x0F001000u
#define RSVC_VERSION  1

typedef int32_t (*rsvc_fn)(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3);

/* errors (negated) */
#define RSVC_EPERM    1
#define RSVC_ENOENT   2
#define RSVC_EIO      5
#define RSVC_EBADF    9
#define RSVC_EAGAIN   11
#define RSVC_ENOMEM   12
#define RSVC_EACCES   13
#define RSVC_EFAULT   14
#define RSVC_EBUSY    16
#define RSVC_EEXIST   17
#define RSVC_ENODEV   19
#define RSVC_ENOTDIR  20
#define RSVC_EISDIR   21
#define RSVC_EINVAL   22
#define RSVC_EMFILE   24
#define RSVC_ENOSPC   28
#define RSVC_EPIPE    32      /* PRESENT: the screen was taken back by the firmware (see below) */
#define RSVC_ENAMETOOLONG 36
#define RSVC_ENOSYS   38      /* unknown op / service switched off */
#define RSVC_ENOTEMPTY 39
#define RSVC_EBADMSG  74      /* AEAD: authentication failed; INFLATE: corrupt stream */
#define RSVC_ECONNRESET 104
#define RSVC_ENOTCONN 107
#define RSVC_ETIMEDOUT 110
#define RSVC_ECONNREFUSED 111
#define RSVC_EHOSTUNREACH 113
#define RSVC_EALREADY 114
#define RSVC_EINPROGRESS 115

/* ======== 0x000 probe ======== */
#define RSVC_PROBE         0x000u   /* a1 = rsvc_info_t * (or 0).  r0 = RSVC_VERSION */

#define RSVC_F_CLOCK   (1u << 0)
#define RSVC_F_PRESENT (1u << 1)
#define RSVC_F_FILE    (1u << 2)
#define RSVC_F_NET     (1u << 3)
#define RSVC_F_CPU     (1u << 4)
#define RSVC_F_PAD     (1u << 5)  /* gamepad (0x600): a bonded BLE gamepad is configured on this Nokia */
#define RSVC_F_OVL     (1u << 6)  /* game overlay (0x700): Xbox-button trigger, screenshots, screen recording */
#define RSVC_F_PADMODE (1u << 7)  /* gamepad mode switch (0x602: direct / key emulation) */
#define RSVC_F_OVLPEND (1u << 8)  /* retired 2026-12-11 (still set by rsvc.c): the files go to the card directly now */
#define RSVC_F_GPS     (1u << 9)  /* GPS (0x800): the Nokia's GNSS engine (QMI LOC service of the modem) */

typedef struct {
    uint32_t size;          /* in: sizeof(rsvc_info_t) (the runner writes at most this much) */
    uint32_t version;       /* out: RSVC_VERSION */
    uint32_t features;      /* out: RSVC_F_* available now */
    uint32_t max_files;     /* out: open file limit */
    uint32_t max_socks;     /* out: socket limit */
    uint32_t max_jobs;      /* out: async CPU jobs in flight */
    uint32_t cpus;          /* out: host CPUs (worker threads = 1) */
    uint32_t reserved[9];
} rsvc_info_t;

/* ======== 0x100 clock (host clocks; GetSessionAge / the Nucleus tick run late under load) ======== */
#define RSVC_CLOCK_MONO_US 0x100u   /* r0:r1 = uint64 microseconds of CLOCK_MONOTONIC (never jumps) */
#define RSVC_CLOCK_MONO_MS 0x101u   /* r0 = uint32 milliseconds of the same clock (wraps after 49 days) */
#define RSVC_CLOCK_REAL    0x102u   /* a1 = rsvc_time_t *: wall clock of the Nokia (network time) */

typedef struct {
    uint32_t sec_lo, sec_hi;    /* Unix time, seconds (int64 split) */
    uint32_t usec;
    int32_t utc_offset_s;       /* the host's local zone offset (0 if unknown) */
} rsvc_time_t;

/* ======== 0x200 direct frame present ========
 * The ELF hands whole frames to the runner's display path (the same path the EL71 LCD model feeds: Nokia panel,
 * screenshots, IPC viewer), bypassing the firmware LCD layer, its redraw and the MMI round trip.
 * Rules: ACQUIRE only while the ELF's own full-screen GUI is focused (onfocus; IsGuiOnTop(id)), RELEASE in onunfocus /
 * onclose.  While acquired the frame replaces the EL71 screen contents (as if the ELF wrote the panel's GRAM).
 * If the firmware draws on the panel while acquired (an incoming call, a popup, the GUI lost focus without
 * RELEASE...), the runner gives the screen back to it at once: FRAME then answers -RSVC_EPIPE until the next ACQUIRE
 * -> the ELF falls back to its LCD-layer path (and ACQUIREs again in its next onfocus). */
#define RSVC_PRESENT_ACQUIRE 0x200u /* r0 = 0 */
#define RSVC_PRESENT_FRAME   0x201u /* a1 = pixels, a2 = w | h << 16, a3 = RSVC_PF_*.  r0 = frame number (> 0) */
#define RSVC_PRESENT_RELEASE 0x202u /* r0 = 0 */
#define RSVC_PRESENT_STATUS  0x203u /* r0 = 1 acquired, 0 not, -RSVC_EPIPE taken back */

/* frame formats: 240x320 (upright), or 320x240 with ROT90 / ROT270; rows packed (stride = w) */
#define RSVC_PF_RGB565   0x0u       /* uint16 RGB565 */
#define RSVC_PF_XRGB8888 0x1u       /* uint32 0x00RRGGBB (the GPU path's frame format) */
#define RSVC_PF_ROT90    0x10u      /* 320x240 -> screen (x, y) = frame (y, 239 - x): frame top on the screen's right
                                       edge (OpenLara / Tux Racer landscape: phone turned, keypad on the right) */
#define RSVC_PF_ROT270   0x20u      /* 320x240 -> screen (x, y) = frame (319 - y, x): frame top on the left edge */

/* ======== 0x300 fast files ========
 * A host folder of the Nokia (default: "elfdata" next to the EL71 card image, e.g. /data/local/el71n/elfdata;
 * env EL71_ELFDATA), NOT the EL71 card: the card is a FAT image the firmware has mounted and caches, so nothing but
 * the firmware ever writes it.  The folder is reachable only through this API (the EL71 file manager does not see
 * it).  Paths: relative to that root, '/' or '\' separated, no "." / ".." / empty parts, <= 255 bytes,
 * <= 16 levels; symlinks are never followed.  Names are host bytes (use ASCII / UTF-8). */
#define RSVC_FILE_OPEN    0x300u    /* a1 = path, a2 = RSVC_O_*.  r0 = fd */
#define RSVC_FILE_CLOSE   0x301u    /* a1 = fd */
#define RSVC_FILE_READ    0x302u    /* a1 = fd, a2 = buf, a3 = len.  r0 = bytes (0 = end of file) */
#define RSVC_FILE_WRITE   0x303u    /* a1 = fd, a2 = buf, a3 = len.  r0 = bytes */
#define RSVC_FILE_SEEK    0x304u    /* a1 = fd, a2 = offset (int32), a3 = RSVC_SEEK_*.  r0 = new position */
#define RSVC_FILE_STAT    0x305u    /* a1 = path, a2 = rsvc_stat_t * */
#define RSVC_FILE_FSTAT   0x306u    /* a1 = fd, a2 = rsvc_stat_t * */
#define RSVC_FILE_MKDIR   0x307u    /* a1 = path */
#define RSVC_FILE_UNLINK  0x308u    /* a1 = path (a file, or an empty folder) */
#define RSVC_FILE_READDIR 0x309u    /* a1 = folder path ("" = root), a2 = index, a3 = rsvc_dirent_t *.  -ENOENT = end */

#define RSVC_O_RDONLY 0x0u
#define RSVC_O_WRONLY 0x1u
#define RSVC_O_RDWR   0x2u
#define RSVC_O_CREAT  0x40u
#define RSVC_O_EXCL   0x80u
#define RSVC_O_TRUNC  0x200u
#define RSVC_O_APPEND 0x400u
#define RSVC_SEEK_SET 0
#define RSVC_SEEK_CUR 1
#define RSVC_SEEK_END 2

typedef struct {
    uint32_t size_lo, size_hi;
    uint32_t mtime;             /* Unix seconds */
    uint32_t is_dir;            /* 1 folder, 0 file */
} rsvc_stat_t;

typedef struct {
    rsvc_stat_t st;
    char name[128];             /* 0-terminated; longer names are skipped by READDIR */
} rsvc_dirent_t;

/* ======== 0x400 network: TCP / UDP client sockets on the Nokia's own network (Wi-Fi / LTE) ========
 * Non-blocking only (an op never waits): CONNECT answers -EINPROGRESS, then POLL for RSVC_POLLOUT; SEND / RECV
 * answer -EAGAIN.  No listening / bound sockets.  Loopback and broadcast / multicast destinations are refused.
 * UDP sockets are "connected" (CONNECT sets the peer; SEND / RECV as with TCP).  Off when the runner's network is
 * off (EL71_NET=0) or EL71_RSVC_NET=0.  Addresses: IPv4, uint32 in memory order (a.b.c.d = a | b<<8 | c<<16 | d<<24). */
#define RSVC_NET_SOCKET      0x400u /* a1 = RSVC_SOCK_TCP / RSVC_SOCK_UDP.  r0 = sock */
#define RSVC_NET_CONNECT     0x401u /* a1 = sock, a2 = ipv4, a3 = port.  r0 = 0 / -EINPROGRESS */
#define RSVC_NET_SEND        0x402u /* a1 = sock, a2 = buf, a3 = len.  r0 = bytes / -EAGAIN */
#define RSVC_NET_RECV        0x403u /* a1 = sock, a2 = buf, a3 = len.  r0 = bytes, 0 = peer closed / -EAGAIN */
#define RSVC_NET_CLOSE       0x404u /* a1 = sock */
#define RSVC_NET_POLL        0x405u /* a1 = sock, a2 = RSVC_POLL* wanted.  r0 = RSVC_POLL* ready now */
#define RSVC_NET_ERROR       0x406u /* a1 = sock.  r0 = pending socket error (-errno) or 0 (e.g. after POLLERR) */
#define RSVC_NET_RESOLVE     0x407u /* a1 = host name (or dotted quad).  r0 = query handle */
#define RSVC_NET_RESOLVE_GET 0x408u /* a1 = handle, a2 = uint32 * ipv4 out.  r0 = 0 done (handle freed) / -EAGAIN /
                                       -ENOENT no such name / -ETIMEDOUT */

#define RSVC_SOCK_TCP 1
#define RSVC_SOCK_UDP 2
#define RSVC_POLLIN   0x1u
#define RSVC_POLLOUT  0x4u
#define RSVC_POLLERR  0x8u
#define RSVC_POLLHUP  0x10u

/* ======== 0x500 compute: host primitives (the runner's own code on the A53, never ELF code on a host thread) ======== */
#define RSVC_CPU_MEMCPY      0x500u /* a1 = dst, a2 = src, a3 = len (memmove).  r0 = 0 */
#define RSVC_CPU_MEMSET      0x501u /* a1 = dst, a2 = byte, a3 = len.  r0 = 0 */
#define RSVC_CPU_SHA256      0x502u /* a1 = data, a2 = len, a3 = out[32] */
#define RSVC_CPU_SHA256_INIT 0x503u /* a1 = rsvc_sha256_ctx_t * */
#define RSVC_CPU_SHA256_ADD  0x504u /* a1 = ctx, a2 = data, a3 = len */
#define RSVC_CPU_SHA256_END  0x505u /* a1 = ctx, a2 = out[32] (ctx stays usable: more ADD continues the stream) */
#define RSVC_CPU_AEAD        0x510u /* a1 = rsvc_aead_t *.  r0 = 0 / -EBADMSG (open: tag mismatch, data untouched) */
#define RSVC_CPU_INFLATE     0x520u /* a1 = rsvc_inflate_t *.  r0 = 0 / -EBADMSG / -ENOSPC (out too small) */
#define RSVC_CPU_X25519      0x530u /* a1 = out[32], a2 = scalar[32], a3 = point u[32] (0 = base point 9).  r0 = 0 /
                                       -EINVAL (all-zero result: low-order point) */
#define RSVC_CPU_P256_VERIFY 0x531u /* a1 = rsvc_ecdsa_t *.  r0 = 1 valid / 0 invalid */
/* async: the same ops on a host worker thread.  SUBMIT copies the inputs at once (the ELF may reuse its buffers);
 * the results are written to the ELF's output buffers by the JOB_POLL that returns != -EAGAIN (on the ELF's
 * thread, so an ELF buffer freed meanwhile cannot hurt the runner: it is re-checked then).  Job ops: AEAD, INFLATE,
 * X25519 (args in rsvc_job_t.a[0..2]), P256_VERIFY. */
#define RSVC_CPU_SUBMIT      0x5F0u /* a1 = rsvc_job_t *.  r0 = 0 (job started) / -EBUSY (max_jobs in flight) */
#define RSVC_CPU_JOB_POLL    0x5F1u /* a1 = rsvc_job_t *.  r0 = -EAGAIN running, else the op's result */

typedef struct { uint8_t opaque[128]; } rsvc_sha256_ctx_t;   /* runner state, keep it 4-aligned */

#define RSVC_AEAD_CHACHA20_POLY1305 1   /* key 32, iv 12, tag 16 (RFC 8439) */
#define RSVC_AEAD_AES_GCM           2   /* key 16/24/32, iv 12, tag 16 */
typedef struct {
    uint32_t alg;               /* RSVC_AEAD_* */
    uint32_t encrypt;           /* 1 = seal (writes tag), 0 = open (checks tag) */
    uint32_t key, key_len;
    uint32_t iv, iv_len;
    uint32_t aad, aad_len;
    uint32_t data, data_len;    /* in place */
    uint32_t tag;               /* 16 bytes */
} rsvc_aead_t;

#define RSVC_INFLATE_RAW  0
#define RSVC_INFLATE_ZLIB 1
#define RSVC_INFLATE_GZIP 2
typedef struct {
    uint32_t in, in_len;
    uint32_t out, out_cap;      /* out_cap <= 16 MB */
    uint32_t format;            /* RSVC_INFLATE_* */
    uint32_t out_len;           /* out: bytes written */
    uint32_t in_used;           /* out: input bytes consumed */
} rsvc_inflate_t;

typedef struct {
    uint32_t hash, hash_len;    /* message digest (any length; used as ECDSA "bits2int") */
    uint32_t pub, pub_len;      /* public key: 65 bytes 04 || X || Y */
    uint32_t sig, sig_len;      /* raw r || s (64 bytes) */
} rsvc_ecdsa_t;

typedef struct {
    uint32_t op;                /* RSVC_CPU_AEAD / INFLATE / X25519 / P256_VERIFY */
    uint32_t a[3];              /* the op's a1..a3 (struct pointers as for the synchronous call) */
    uint32_t id;                /* runner's: do not touch while the job runs */
    int32_t result;             /* out: as the synchronous op */
    uint32_t host_us;           /* out: worker time */
    uint32_t reserved;
} rsvc_job_t;

/* ======== 0x600 gamepad: Bluetooth LE game controller (Xbox Wireless Controller) owned by the runner ========
 * The runner connects the gamepad that KaiOS bonded and turns it into EL71 keys (d-pad = joystick, A = OK, B / View
 * = right soft, Menu = left soft, X = 5, Y = #, LB = *, RB = #; EL71_PAD_MAP); STATE gives the raw / analog state.
 * An ELF that reads the pad itself (a game) can switch the key mapping off with KEYS 0: it stays off while the ELF
 * calls STATE at least every 3 s (so a crashed ELF cannot leave the keys dead), KEYS 1 = on again at once. */
#define RSVC_PAD_STATE 0x600u   /* a1 = rsvc_pad_t *.  r0 = RSVC_PAD_ST_* (the same as .state) */
#define RSVC_PAD_KEYS  0x601u   /* a1 = 1 EL71 keys from the pad (default) / 0 off (see above).  r0 = 0 */
#define RSVC_PAD_MODE  0x602u   /* a1 = RSVC_PADM_* to set, or RSVC_PADM_QUERY.  r0 = the mode now.  Kept in
                                   $EL71N_DIR/pad.mode (survives restarts).  For the overlay's menu. */
#define RSVC_PADM_DIRECT 0      /* default: games may read the pad (STATE) and switch its EL71 keys off (KEYS 0) */
#define RSVC_PADM_KEYS   1      /* key emulation only: KEYS 0 is ignored, STATE says RSVC_PAD_ST_OFF to games, so
                                   they use the EL71 keys the pad makes (the overlay's INFO still shows the pad) */
#define RSVC_PADM_QUERY  0xFFFFFFFFu

#define RSVC_PAD_ST_OFF    0    /* no gamepad support (no bond, EL71_PAD=0, EL71 Bluetooth off) */
#define RSVC_PAD_ST_SEARCH 1    /* waiting for the pad (switched off / out of range): press its Xbox button */
#define RSVC_PAD_ST_SETUP  2    /* connecting: encryption, GATT */
#define RSVC_PAD_ST_READY  3    /* reports flowing */

/* buttons bits (= btpad.h PADB_*) */
#define RSVC_PAD_A      (1u << 0)
#define RSVC_PAD_B      (1u << 1)
#define RSVC_PAD_X      (1u << 2)
#define RSVC_PAD_Y      (1u << 3)
#define RSVC_PAD_LB     (1u << 4)
#define RSVC_PAD_RB     (1u << 5)
#define RSVC_PAD_VIEW   (1u << 6)
#define RSVC_PAD_MENU   (1u << 7)
#define RSVC_PAD_XBOX   (1u << 8)
#define RSVC_PAD_LS     (1u << 9)   /* left stick click */
#define RSVC_PAD_RS     (1u << 10)
#define RSVC_PAD_SHARE  (1u << 11)
#define RSVC_PAD_UP     (1u << 12)  /* d-pad */
#define RSVC_PAD_DOWN   (1u << 13)
#define RSVC_PAD_LEFT   (1u << 14)
#define RSVC_PAD_RIGHT  (1u << 15)
#define RSVC_PAD_LT     (1u << 16)  /* trigger pressed past ~40 % */
#define RSVC_PAD_RT     (1u << 17)
#define RSVC_PAD_SUP    (1u << 18)  /* left stick pushed (past ~50 %, with hysteresis) */
#define RSVC_PAD_SDOWN  (1u << 19)
#define RSVC_PAD_SLEFT  (1u << 20)
#define RSVC_PAD_SRIGHT (1u << 21)

typedef struct {
    uint32_t size;              /* in: sizeof(rsvc_pad_t) (the runner writes at most this much) */
    uint32_t state;             /* out: RSVC_PAD_ST_* */
    uint32_t seq;               /* out: reports received since the runner started (changes = new data) */
    uint32_t buttons;           /* out: RSVC_PAD_* bits */
    int16_t lx, ly;             /* out: left stick -32768..32767, centre 0; y: up = negative */
    int16_t rx, ry;             /* out: right stick */
    uint16_t lt, rt;            /* out: triggers 0..1023 */
    uint8_t hat;                /* out: d-pad 0 centre, 1 up, 2 up-right, 3 right ... 8 up-left */
    int8_t battery;             /* out: % or -1 unknown */
    uint8_t keys;               /* out: 1 EL71 keys from the pad on, 0 off (RSVC_PAD_KEYS) */
    uint8_t reserved0;
    uint32_t age_ms;            /* out: ms since the last report (0xFFFFFFFF none yet) */
    uint32_t reserved[4];
} rsvc_pad_t;

/* ======== 0x700 game overlay: trigger, screenshots, screen recording (one overlay daemon ELF) ========
 * Trigger: the Xbox button of the gamepad (or an EL71 key mapped to XBOX in pad.map; test hooks: the Linux key
 * KEY_HOMEPAGE 172 = evinj "xbox", a scenario "key XBOX").  The runner counts its presses no matter who has the
 * screen or the pad (firmware menus, Java, an ELF with direct present or KEYS 0); the daemon polls POLL from a
 * timer (~100 ms).  Nothing happens on the button until a daemon has polled (and 5 s after its last POLL, it is
 * considered gone).  At each press the runner freezes the frame the panel shows (before the overlay is drawn):
 * SHOT RSVC_SHOT_FROZEN saves exactly that frame, FRAME copies it for the overlay's background.
 * GRAB 1 while the overlay is open: the gamepad's EL71 keys are on even if a game switched them off (KEYS 0), and
 * PAD_STATE reports no buttons / centred sticks to the game; renewed by every POLL, it ends 3 s after the last one.
 * Files (2026-12-11): straight onto the memory card when 4:\ is Linux files (mmc_fs.h, EL71_MMC_FS, the default):
 * 4:\Pictures\ (screenshots) and 4:\Videos\ (recordings), the firmware's own folders - its file manager sees a new
 * file at the next listing.  Otherwise (no card, EL71_MMC_FS=0, EL71_OVL_CARD=0) the host folder EL71_OVL_DIR,
 * default /data/media/0/EL71 (= /sdcard/EL71) when /data/media/0 exists, else "<elfdata>/EL71", with Screenshots/
 * and Videos/ inside it (sd.sh moveshots moves those onto the microSD after EL71 exits).  INFO .files_to says which.
 * Names EL71_YYYYMMDD_HHMMSS.png / .avi (local time; _2, _3... on a clash).
 * Retired (-ENOSYS, numbers not reused): 0x703 SHOT_READ, 0x708 PEND, 0x709 PEND_READ, 0x70A PEND_DONE,
 * 0x70B CARD_WRITE (the "copy to the card" flow of the overlay before 2026-12-11). */
#define RSVC_OVL_POLL      0x700u   /* a1 = 0.  r0 = Xbox-button presses since the last POLL (then reset) */
#define RSVC_OVL_GRAB      0x701u   /* a1 = 1 overlay open / 0 closed.  r0 = 0 */
#define RSVC_OVL_SHOT      0x702u   /* a1 = rsvc_ovl_file_t * (out, or 0), a2 = RSVC_SHOT_*.  PNG 240x320.  r0 = 0 /
                                       -ENOSPC (< 2 MB free) / -EIO.  .dir = "4:\Pictures" on the card, else the
                                       host folder */
#define RSVC_OVL_REC       0x704u   /* a1 = 1 start / 0 stop, a2 = time limit in s (0 = default 600, max 3600),
                                       a3 = rsvc_ovl_file_t * (out, or 0).  r0 = 0 / -EALREADY / -ENOSPC (less
                                       than EL71_REC_MINFREE_MB free: default 20 MB on the card, 200 MB on the
                                       Nokia) / -EIO.  Start writes AVI (MJPEG 20 fps + PCM); a recording stops by
                                       itself at the time limit or when the space runs out (INFO .rec_end) */
#define RSVC_OVL_INFO      0x705u   /* a1 = rsvc_ovl_info_t *.  r0 = 0 */
#define RSVC_OVL_FRAME     0x706u   /* a1 = buf (240*320 RGB565, 153600 bytes), a2 = RSVC_OVLF_*: the frame frozen
                                       at the last press.  r0 = 0 */
#define RSVC_OVL_VOLUME    0x707u   /* a1 = int32 steps of 3 dB (0 = query): the runner's master volume on top of
                                       everything EL71 plays (not in recordings).  r0 = dB: 0 full .. -45, -99 = mute */
#define RSVC_OVL_PAD_PAIR  0x70Cu   /* a1 = seconds (10..600): look for a gamepad in pairing mode and pair it (the
                                       runner's own BLE pairing, pad.bond; replaces the stored pad when one pairs);
                                       0 = stop looking; RSVC_PAIR_FORGET = delete the stored pad (disconnects it).
                                       r0 = 0 / -ENODEV no gamepad support (EL71_PAD=0, no Bluetooth).  Progress:
                                       INFO .pad_pair_s, .pad_bonded, .pad_state */
#define RSVC_PAIR_FORGET 0xFFFFFFFFu

#define RSVC_SHOT_FROZEN 0u         /* the frame at the last Xbox-button press (the screen under the overlay) */
#define RSVC_SHOT_NOW    1u         /* the panel right now */
#define RSVC_OVLF_DIM    1u         /* FRAME: darkened to 1/2 (a background for text) */

typedef struct {
    uint32_t size;              /* in: sizeof(rsvc_ovl_file_t) */
    uint32_t bytes;             /* out: file size so far */
    char name[48];              /* out: file name, 0-terminated */
    char dir[96];               /* out: folder: "4:\Pictures" / "4:\Videos" (on the card) or the host folder */
} rsvc_ovl_file_t;

#define RSVC_REC_OFF     0
#define RSVC_REC_ON      1
typedef struct {
    uint32_t size;              /* in: sizeof(rsvc_ovl_info_t); out: the runner's size (fields past the caller's
                                   size are not written; check .size before using fields added later) */
    uint32_t rec;               /* out: RSVC_REC_* */
    uint32_t rec_ms;            /* out: length of the current / last recording */
    uint32_t rec_frames;        /* out: video frames written */
    uint32_t rec_kb;            /* out: file size */
    uint32_t rec_limit_s;       /* out: time limit of the current / last recording */
    int32_t rec_end;            /* out: why the last one ended: 0 STOP, -ETIMEDOUT limit, -ENOSPC disk, -EIO */
    uint32_t fps_x10;           /* out: panel frames per second x10 in the 2 s before the last press */
    uint32_t host_mem_kb;       /* out: Nokia MemAvailable */
    uint32_t disk_free_mb;      /* out: free space where new files go (.files_to) */
    int32_t pad_battery;        /* out: % or -1 */
    uint32_t pad_state;         /* out: RSVC_PAD_ST_* */
    int32_t volume_db;          /* out: as VOLUME */
    uint32_t audio;             /* out: 1 = the recording has a sound track (the EL71 mix) */
    uint32_t presses;           /* out: Xbox-button presses since the start */
    uint32_t retired0[2];       /* were pend_shots / pend_videos (before 2026-12-11): 0 */
    uint32_t card;              /* out: what 4:\ is: RSVC_CARD_NONE (0, older runners too), _IMAGE, _SD (the Nokia's
                                   microSD) */
    uint32_t reserved[2];
    /* 2026-12-11 (present when .size >= sizeof this struct) */
    uint32_t files_to;          /* out: RSVC_FILES_* where SHOT / REC write now */
    int32_t battery;            /* out: Nokia battery % (0..100) or -1 unknown */
    uint32_t charging;          /* out: 1 charger connected */
    uint32_t pad_pair_s;        /* out: seconds left of a pairing search (PAD_PAIR), 0 none */
    uint32_t pad_bonded;        /* out: 1 a gamepad is paired (pad.bond) */
    uint32_t ext_free_kb;       /* out: free KB of the runner's extra ELF heap (exthp, EL71_EXTHEAP_MB; 0 off) = what
                                   an ELF's GetFreeRamAvail returns when it is on (SieHelper etc.) */
    uint32_t ext_size_kb;       /* out: its size, 0 = off (the firmware's own heap: its GetFreeRamAvail A0092F9B) */
    uint32_t reserved2[1];
} rsvc_ovl_info_t;

#define RSVC_CARD_NONE   0
#define RSVC_CARD_IMAGE  1
#define RSVC_CARD_SD     2

#define RSVC_FILES_HOST  0          /* the Nokia's folder (EL71_OVL_DIR / /sdcard/EL71) */
#define RSVC_FILES_CARD  1          /* the memory card 4:\ (Pictures\, Videos\) */

/* ======== 0x800 GPS: the Nokia's own GNSS receiver (Qualcomm modem engine, QMI LOC service) ========
 * The engine runs only while at least one ELF holds a session (OPEN .. CLOSE) AND EL71 is awake: whenever the runner's
 * power manager lets the phone sleep (screen dark / keypad locked / flip closed, ~15 s later: dev/pm.c) the engine is
 * stopped (state RSVC_GPS_ST_PAUSED, the phone suspends as without GPS); when EL71 wakes up (key, flip, call...) it is
 * started again by itself (state SEARCH, then FIX again: a warm start, usually a few seconds).  With EL71_SUSPEND=0 the
 * engine is never paused.  The ELF just polls GET (~1 Hz); a session whose ELF has not called GET / SATS for 15 s
 * (crashed, killed) is closed by the runner, and all sessions end when EL71 exits.  KaiOS's own location stack is
 * not touched (the runner is one more LOC client of the modem, like the GPS HAL).
 * Positions: WGS-84, the engine's final fixes only (session status "success"; the coarse cell-based estimates it
 * reports while searching are not passed on).  Indoors there is usually no fix: GET says SEARCH with the satellites
 * it hears (sats_view, SATS). */
#define RSVC_GPS_OPEN  0x800u   /* a1 = 0.  r0 = session handle (> 0) / -ENODEV no GNSS (no LOC service: PC, qemu) /
                                   -EMFILE (RSVC_GPS_MAX_SESSIONS open) */
#define RSVC_GPS_CLOSE 0x801u   /* a1 = handle.  r0 = 0 / -EBADF.  The last CLOSE stops the engine */
#define RSVC_GPS_GET   0x802u   /* a1 = handle, a2 = rsvc_gps_t * (in: .size).  r0 = RSVC_GPS_ST_* (= .state) */
#define RSVC_GPS_SATS  0x803u   /* a1 = handle, a2 = rsvc_gps_sat_t array, a3 = max entries.  r0 = entries written
                                   (the satellites of the engine's last report, strongest first) */
#define RSVC_GPS_MAX_SESSIONS 4
#define RSVC_GPS_MAX_SATS 64

#define RSVC_GPS_ST_OFF      0  /* no engine (not started yet) */
#define RSVC_GPS_ST_STARTING 1  /* start requested, waiting for the engine */
#define RSVC_GPS_ST_SEARCH   2  /* engine on, no current fix (the last one, if any, stays in the struct: .fix_age_ms) */
#define RSVC_GPS_ST_FIX      3  /* a fix within the last 3 s */
#define RSVC_GPS_ST_PAUSED   4  /* EL71 idle (phone may sleep): engine stopped, restarts when EL71 wakes */
#define RSVC_GPS_ST_ERROR    5  /* the engine refused to start / the modem went away: the runner retries every 10 s */

/* rsvc_gps_t.valid */
#define RSVC_GPSV_POS    (1u << 0)  /* lat_e7 / lon_e7 (set once a fix was ever received in this session) */
#define RSVC_GPSV_ALT    (1u << 1)  /* alt_cm (mean sea level) */
#define RSVC_GPSV_ALTELL (1u << 2)  /* alt_ell_cm (WGS-84 ellipsoid) */
#define RSVC_GPSV_SPEED  (1u << 3)
#define RSVC_GPSV_COURSE (1u << 4)
#define RSVC_GPSV_HACC   (1u << 5)
#define RSVC_GPSV_VACC   (1u << 6)
#define RSVC_GPSV_TIME   (1u << 7)  /* utc_ms */
#define RSVC_GPSV_DOP    (1u << 8)

typedef struct {
    uint32_t size;              /* in: sizeof(rsvc_gps_t); out: the runner's size (fields past the caller's size are
                                   not written) */
    uint32_t state;             /* out: RSVC_GPS_ST_* */
    uint32_t valid;             /* out: RSVC_GPSV_* of the fields below (last fix) */
    int32_t lat_e7, lon_e7;     /* degrees x 1e7 (north / east positive) */
    int32_t alt_cm;             /* altitude above mean sea level, cm */
    int32_t alt_ell_cm;         /* altitude above the WGS-84 ellipsoid, cm */
    uint32_t speed_cms;         /* horizontal speed, cm/s */
    uint32_t course_cdeg;       /* heading 0..35999 (0.01 degree, 0 = north, clockwise) */
    uint32_t hacc_cm;           /* horizontal uncertainty (circular, 1 sigma ~ 39 %; x1.5 ~ 68 %), cm */
    uint32_t vacc_cm;           /* vertical uncertainty, cm */
    uint32_t utc_ms_lo, utc_ms_hi; /* UTC time of the fix: Unix milliseconds (uint64 split) */
    uint32_t fix_age_ms;        /* ms since the last fix (0xFFFFFFFF: none in this session) */
    uint16_t hdop_x100, pdop_x100;
    uint8_t sats_used;          /* satellites used in the last fix */
    uint8_t sats_view;          /* satellites tracked now (signal > 0) */
    uint8_t sats_known;         /* entries SATS would return now */
    uint8_t tech;               /* technology of the last fix: RSVC_GPST_* bits */
    uint32_t fixes;             /* fixes received since OPEN */
    uint32_t ttff_ms;           /* time to first fix of the current engine run (0: none yet) */
    uint32_t run_ms;            /* time since the engine was (re)started (0 when not running) */
    uint32_t reserved[4];
} rsvc_gps_t;

#define RSVC_GPST_SAT    (1u << 0)  /* satellites */
#define RSVC_GPST_CELL   (1u << 1)
#define RSVC_GPST_WIFI   (1u << 2)
#define RSVC_GPST_SENSOR (1u << 3)

/* rsvc_gps_sat_t.system (the LOC service's numbering) */
#define RSVC_GNSS_GPS     1     /* svid 1..32 */
#define RSVC_GNSS_GALILEO 2     /* svid 301..336 */
#define RSVC_GNSS_SBAS    3     /* svid 33..64, 120..158 */
#define RSVC_GNSS_COMPASS 4
#define RSVC_GNSS_GLONASS 5     /* svid 65..96 */
#define RSVC_GNSS_BDS     6     /* svid 201..237 */
#define RSVC_GNSS_QZSS    7     /* svid 193..197 */
/* rsvc_gps_sat_t.flags */
#define RSVC_SAT_USED     (1u << 0) /* used in the last fix */
#define RSVC_SAT_TRACKED  (1u << 1) /* being tracked (else: searched for / known from almanac) */
#define RSVC_SAT_EPH      (1u << 2) /* has ephemeris */
#define RSVC_SAT_ALM      (1u << 3) /* has almanac */

typedef struct {
    uint16_t svid;              /* engine's satellite id (ranges above) */
    uint8_t system;             /* RSVC_GNSS_* (0 unknown) */
    uint8_t flags;              /* RSVC_SAT_* */
    uint16_t snr_x10;           /* carrier-to-noise, dB-Hz x 10 (0 = not heard) */
    int8_t elev;                /* elevation, degrees (-128 unknown) */
    uint8_t reserved0;
    uint16_t azim;              /* azimuth 0..359 degrees (0xFFFF unknown) */
    uint16_t reserved1;
} rsvc_gps_sat_t;

#endif
