/* dev/rsvc.c — "runner services" for EL71 ELFs on the Nokia (protocol include/rsvc_proto.h, runner side rsvc.h).
 *
 * One swilib entry, RSVC_SWI (0x3F9, empty in the EL71 sw45 library and swi.blib), with a version and sub-commands:
 * probe, host clock, direct frame present (here), fast files (rsvc_fs.c), client sockets (rsvc_net.c), compute
 * primitives (rsvc_cpu.c), gamepad state (rsvc_pad.c).  This device points the entry of ElfPack's RAM library table at HLE slot RSVC_SLOT only
 * while the entry is empty (as gpu.c / pcmout.c do for 0x3F7 / 0x3F8), so a real EL71, an older runner or a library
 * that fills 0x3F9 leave the ELF on its normal firmware paths.  Nothing else changes until an ELF calls the entry:
 * no thread, file, socket or display hook exists before the first call that needs it.
 *
 * Calls: HLE stub on thread F, r0 = op, r1..r3 = a1..a3, result in r0 (r0:r1 for RSVC_CLOCK_MONO_US).
 * Every guest pointer is checked with rsvc_rd / rsvc_wr (ELF RAM, mapped with the right protection) before use.
 * Env: EL71_RSVC=0 never offers the entry; EL71_RSVC_PRESENT / _FILE / _NET / _CPU / _PAD / _OVL / _GPS = 0 switch one service off.
 * Game overlay (0x7xx, rsvc_ovl.c): Xbox-button trigger, screenshots, screen recording, master volume.
 * GPS (0x8xx, gps.c): the Nokia's GNSS engine over QMI LOC.
 *
 * Present: the frame goes into the shadow GRAM (display.h) exactly as if the ELF had written the panel, then
 * display_frame_done() -> listeners (fb backend thread "fb" -> Nokia panel, IPC viewer, PNG).  The firmware's
 * LCD layer, its compose + DMA + DIF/panel model and the MMI's frame handoff are skipped.  While acquired, a frame
 * the FIRMWARE completes on the panel (anything but our own presents, after a 300 ms grace for the ELF's last
 * LCD-layer frame still in flight) means the firmware wants the screen: the runner drops the acquisition at once
 * (FRAME -> -EPIPE) and the firmware's frame is what the panel shows. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "dev.h"
#include "hle.h"
#include "log.h"
#include "mem.h"
#include "timers.h"
#include "display.h"
#include "rsvc.h"
#include "gps.h"
#include "exthp.h"

#define SWILIB_PTR 0xA8F6A490u          /* ElfPack: RAM library table (0 = flash A0074000) */
#define RSVC_SLOT  422                  /* free (gpu 420, pcmout 421, exthp 410..414, hostnet 400..402, runner 496..511) */
#define W(a) (*(volatile uint32_t *)(uintptr_t)(a))

static bool off_present, off_file, off_net, off_cpu, off_pad, off_ovl, off_gps;
static htimer_t *poke_timer;
static uint64_t n_calls;

/* ---- guest memory checks ---- */
bool rsvc_rd(uint32_t a, uint32_t n)
{
    if (!n) return true;
    if (exthp_owns(a) && exthp_owns(a + n - 1) && a + n - 1 >= a) return mem_readable(a, n);   /* big ELF heap 8../9.. */
    if (a < FLASH_BASE || a >= 0xB0000000u || n > 0xB0000000u - a) return false;
    return mem_readable(a, n);
}

bool rsvc_wr(uint32_t a, uint32_t n)
{
    if (!n) return true;
    if (exthp_owns(a) && exthp_owns(a + n - 1) && a + n - 1 >= a) return mem_writable(a, n);  /* big ELF heap */
    if (a < SDRAM_BASE || a >= 0xB0000000u || n > 0xB0000000u - a) return false;
    return mem_writable(a, n);
}

int rsvc_str(uint32_t a, char *out, unsigned max)
{
    for (unsigned i = 0; i < max; i++) {
        if ((i == 0 || ((a + i) & 0xFFF) == 0) && !rsvc_rd(a + i, 1)) return -RSVC_EFAULT;
        char c = *(volatile char *)(uintptr_t)(a + i);
        out[i] = c;
        if (!c) return 0;
    }
    out[max - 1] = 0;
    return -RSVC_ENAMETOOLONG;
}

static bool env_off(const char *name)
{
    const char *e = getenv(name);
    return e && (!strcmp(e, "0") || !strcmp(e, "off"));
}

/* ---- clock ---- */
static uint64_t mono_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000ull + (uint64_t)t.tv_nsec / 1000u;
}

static int32_t clock_real(uint32_t a)
{
    if (!rsvc_wr(a, sizeof(rsvc_time_t))) return -RSVC_EFAULT;
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    struct tm lt;
    time_t s = t.tv_sec;
    long off = localtime_r(&s, &lt) ? lt.tm_gmtoff : 0;
    rsvc_time_t v = { (uint32_t)(uint64_t)t.tv_sec, (uint32_t)((uint64_t)t.tv_sec >> 32), (uint32_t)(t.tv_nsec / 1000),
                      (int32_t)off };
    memcpy((void *)(uintptr_t)a, &v, sizeof v);
    return 0;
}

/* ---- present ---- */
static struct {
    int state;                          /* 1 acquired, 0 not, -RSVC_EPIPE taken back */
    bool in_present, listener;
    uint64_t acq_ns;
    uint32_t frames;                    /* our presents (frame numbers) */
    uint64_t n, ns_sum, ns_max, lost, fw_frames;
} pr;

int rsvc_present_state(void) { return pr.state; }

static void present_log(const char *why)
{
    if (!pr.n) return;
    LOGI("rsvc", "present %s: %llu frames, runner cost %.2f ms avg / %.2f ms max per frame, %llu times taken back",
         why, (unsigned long long)pr.n, pr.ns_sum / 1e6 / pr.n, pr.ns_max / 1e6, (unsigned long long)pr.lost);
}

#define GRACE_NS 300000000ull          /* after ACQUIRE: the ELF's last LCD-layer frame may still be in flight */

static void take_back(rect_t dirty, const char *how)
{
    pr.state = -RSVC_EPIPE;
    pr.lost++;
    LOGI("rsvc", "present: the firmware draws on the panel (%d,%d)-(%d,%d, %s): screen given back to it", dirty.x0,
         dirty.y0, dirty.x1, dirty.y1, how);
}

/* a frame the firmware completed (LCD model -> display_frame_done) while the ELF holds the screen */
static void on_display_frame(const display_t *d, rect_t dirty)
{
    (void)d;
    if (pr.in_present || pr.state != 1) return;
    pr.fw_frames++;
    if (host_now_ns() - pr.acq_ns < GRACE_NS) return;
    take_back(dirty, "frame");
}

static inline uint16_t px565(uint32_t v)
{
    return (uint16_t)(((v >> 8) & 0xF800) | ((v >> 5) & 0x07E0) | ((v >> 3) & 0x001F));
}

static int32_t present_frame(uint32_t pix, uint32_t wh, uint32_t flags)
{
    if (pr.state != 1) return pr.state < 0 ? pr.state : -RSVC_EPERM;
    uint32_t w = wh & 0xFFFF, h = wh >> 16, fmt = flags & 0xF, rot = flags & 0x30;
    if (fmt > RSVC_PF_XRGB8888 || (flags & ~0x3Fu) || rot == 0x30) return -RSVC_EINVAL;
    if (rot ? (w != LCD_H || h != LCD_W) : (w != LCD_W || h != LCD_H)) return -RSVC_EINVAL;
    unsigned bpp = fmt == RSVC_PF_XRGB8888 ? 4 : 2;
    if (!rsvc_rd(pix, w * h * bpp)) return -RSVC_EFAULT;
    uint64_t t0 = host_now_ns();
    display_t *d = display_get();
    /* firmware pixels written since the last frame boundary and not yet flushed (its frame_done would come later,
     * and ours would swallow its dirty rect): the firmware is drawing now -> its turn, and its pixels stay */
    if (d->dirty.x0 < d->dirty.x1 && t0 - pr.acq_ns >= GRACE_NS) {
        take_back(d->dirty, "pending pixels");
        return pr.state;
    }
    const uint16_t *s16 = (const uint16_t *)(uintptr_t)pix;
    const uint32_t *s32 = (const uint32_t *)(uintptr_t)pix;
    if (!rot) {
        for (int y = 0; y < LCD_H; y++) {
            uint16_t *o = d->pix + y * d->stride;
            if (bpp == 2) memcpy(o, s16 + y * LCD_W, LCD_W * 2);
            else for (int x = 0; x < LCD_W; x++) o[x] = px565(s32[y * LCD_W + x]);
        }
    } else {
        /* ROT90: screen (x, y) = frame (y, 239 - x); ROT270: screen (x, y) = frame (319 - y, x).  Frame stride w = 320 */
        for (int y = 0; y < LCD_H; y++) {
            uint16_t *o = d->pix + y * d->stride;
            int fx = rot == RSVC_PF_ROT90 ? y : LCD_H - 1 - y;
            if (rot == RSVC_PF_ROT90) {
                if (bpp == 2) for (int x = 0; x < LCD_W; x++) o[x] = s16[(LCD_W - 1 - x) * LCD_H + fx];
                else for (int x = 0; x < LCD_W; x++) o[x] = px565(s32[(LCD_W - 1 - x) * LCD_H + fx]);
            } else {
                if (bpp == 2) for (int x = 0; x < LCD_W; x++) o[x] = s16[x * LCD_H + fx];
                else for (int x = 0; x < LCD_W; x++) o[x] = px565(s32[x * LCD_H + fx]);
            }
        }
    }
    display_mark_dirty(0, 0, LCD_W, LCD_H);
    pr.in_present = true;
    display_frame_done();
    pr.in_present = false;
    uint64_t dt = host_now_ns() - t0;
    pr.n++, pr.ns_sum += dt;
    if (dt > pr.ns_max) pr.ns_max = dt;
    if (pr.n % 1000 == 0) present_log("running");
    if (++pr.frames == 0 || pr.frames > 0x7FFFFFFFu) pr.frames = 1;
    return (int32_t)pr.frames;
}

static int32_t present_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    if (off_present) return -RSVC_ENOSYS;
    switch (op) {
    case RSVC_PRESENT_ACQUIRE:
        if (!pr.listener) { display_add_listener(on_display_frame); pr.listener = true; }
        if (pr.state != 1) LOGI("rsvc", "present: ELF took the screen%s", pr.state < 0 ? " again" : "");
        pr.state = 1;
        pr.acq_ns = host_now_ns();
        return 0;
    case RSVC_PRESENT_FRAME:
        return present_frame(a1, a2, a3);
    case RSVC_PRESENT_RELEASE:
        if (pr.state == 1) LOGI("rsvc", "present: ELF gave the screen back");
        if (pr.state == 1) present_log("released");
        pr.state = 0;
        return 0;
    case RSVC_PRESENT_STATUS:
        return pr.state;
    }
    return -RSVC_ENOSYS;
}

/* ---- probe ---- */
static int32_t probe(uint32_t a)
{
    if (a) {
        if (!rsvc_rd(a, 4)) return -RSVC_EFAULT;
        uint32_t size = W(a);
        if (size > sizeof(rsvc_info_t)) size = sizeof(rsvc_info_t);
        if (size < 8 || !rsvc_wr(a, size)) return -RSVC_EFAULT;
        rsvc_info_t v;
        memset(&v, 0, sizeof v);
        v.size = sizeof v;
        v.version = RSVC_VERSION;
        v.features = RSVC_F_CLOCK | (off_present ? 0 : RSVC_F_PRESENT) | (!off_file && rsvc_fs_available() ? RSVC_F_FILE : 0) |
                     (!off_net && rsvc_net_available() ? RSVC_F_NET : 0) | (off_cpu ? 0 : RSVC_F_CPU) |
                     (!off_pad && rsvc_pad_available() ? RSVC_F_PAD | RSVC_F_PADMODE : 0) | (!off_ovl && rsvc_ovl_available() ? RSVC_F_OVL | RSVC_F_OVLPEND : 0) |
                     (!off_gps && rsvc_gps_available() ? RSVC_F_GPS : 0);
        v.max_files = rsvc_fs_max();
        v.max_socks = rsvc_net_max();
        v.max_jobs = rsvc_cpu_max_jobs();
        long n = sysconf(_SC_NPROCESSORS_ONLN);
        v.cpus = n > 0 ? (uint32_t)n : 1;
        memcpy((void *)(uintptr_t)a, &v, size);
        if (log_once(0x5253564300000000ull))
            LOGI("rsvc", "ELF probed the runner services: v%u, features %#x", RSVC_VERSION, v.features);
    }
    return RSVC_VERSION;
}

void rsvc_call(cpu_regs_t *r)
{
    uint32_t op = r->r[0], a1 = r->r[1], a2 = r->r[2], a3 = r->r[3];
    n_calls++;
    int32_t ret;
    switch (op >> 8) {
    case 0x0:
        ret = op == RSVC_PROBE ? probe(a1) : -RSVC_ENOSYS;
        break;
    case 0x1:
        if (op == RSVC_CLOCK_MONO_US) {
            uint64_t v = mono_us();
            r->r[0] = (uint32_t)v;
            r->r[1] = (uint32_t)(v >> 32);
            return;
        }
        ret = op == RSVC_CLOCK_MONO_MS ? (int32_t)(uint32_t)(mono_us() / 1000u) : op == RSVC_CLOCK_REAL ? clock_real(a1) : -RSVC_ENOSYS;
        break;
    case 0x2:
        ret = present_call(op, a1, a2, a3);
        break;
    case 0x3:
        if (off_file) { ret = -RSVC_ENOSYS; break; }
        rsvc_fs_call(r);
        return;
    case 0x4:
        if (off_net) { ret = -RSVC_ENOSYS; break; }
        rsvc_net_call(r);
        return;
    case 0x5:
        if (off_cpu) { ret = -RSVC_ENOSYS; break; }
        rsvc_cpu_call(r);
        return;
    case 0x6:
        ret = off_pad ? -RSVC_ENOSYS : rsvc_pad_call(op, a1, a2, a3);
        break;
    case 0x7:
        ret = off_ovl ? -RSVC_ENOSYS : rsvc_ovl_call(op, a1, a2, a3);
        break;
    case 0x8:
        ret = off_gps ? -RSVC_ENOSYS : rsvc_gps_call(op, a1, a2, a3);
        break;
    default:
        /* e.g. an ELF calling swilib 0x3F9 as IsAnyOfAccessoriesConnected(ids, n) (NSG library): op = a pointer
         * -> -ENOSYS (nonzero, but an EL71 ELF cannot have used that function: the entry is empty there) */
        ret = -RSVC_ENOSYS;
        if (log_once(0x5253560000000000ull | op)) LOGW("rsvc", "unknown op %#x (lr=%08x)", op, r->r[14]);
    }
    r->r[0] = (uint32_t)ret;
}

/* ElfPack builds its RAM library ~25 s after boot (and may rebuild it): keep our entry there while it is empty */
void rsvc_poke(void)
{
    uint32_t t = W(SWILIB_PTR), a = t + 4 * RSVC_SWI, v = hle_slot_addr(RSVC_SLOT);
    if (!t || !mem_writable(a, 4)) return;
    uint32_t cur = W(a);
    if (cur == v) return;
    if (cur < 0xFFFF0000u) {
        if (log_once(0x5253564300000000ull | cur)) LOGW("rsvc", "swilib %03X is used (%08x): runner services not offered", RSVC_SWI, cur);
        return;
    }
    W(a) = v;
    LOGI("rsvc", "swilib %03X -> HLE slot %u (runner services v%u offered to ELFs)", RSVC_SWI, RSVC_SLOT, RSVC_VERSION);
}
/* every 100 ms until the entry is in place, then every 2 s: ElfPack starts its daemons right after building the
 * table, and a daemon that probes at once must already find the entry (seen on the PC: 2 s polling lost the race) */
static bool poked;
static void poke(void *o)
{
    (void)o;
    rsvc_poke();
    uint32_t t = W(SWILIB_PTR);
    bool ok = t && mem_readable(t + 4 * RSVC_SWI, 4) && W(t + 4 * RSVC_SWI) == hle_slot_addr(RSVC_SLOT);
    if (ok != poked) {
        poked = ok;
        htimer_periodic_at(poke_timer, host_now_ns() + (ok ? 2000000000ull : 100000000ull), ok ? 2000000000ull : 100000000ull);
    }
}

static int rsvc_init(void)
{
    if (env_off("EL71_RSVC")) return 0;
    off_present = env_off("EL71_RSVC_PRESENT");
    off_file = env_off("EL71_RSVC_FILE");
    off_net = env_off("EL71_RSVC_NET");
    off_cpu = env_off("EL71_RSVC_CPU");
    off_pad = env_off("EL71_RSVC_PAD");
    off_ovl = env_off("EL71_RSVC_OVL");
    off_gps = env_off("EL71_RSVC_GPS");
    rsvc_ovl_init(off_ovl);
    hle_bind_fn(RSVC_SLOT, (void *)rsvc_call, 0, "rsvc");
    poke_timer = htimer_new("rsvc", poke, NULL);
    htimer_periodic_at(poke_timer, host_now_ns() + 100000000ull, 100000000ull);
    return 0;
}

static void rsvc_fini(void)
{
    rsvc_ovl_fini();
    rsvc_gps_fini();
    if (!n_calls) return;
    present_log("at exit");
    rsvc_fs_fini();
    rsvc_net_fini();
    rsvc_cpu_fini();
    LOGI("rsvc", "%llu calls", (unsigned long long)n_calls);
}

EL71_DEVICE(rsvc, .init = rsvc_init, .fini = rsvc_fini, .prio = 113);
