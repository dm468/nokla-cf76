/* hle_misc.c — small HLE stubs nobody else owned yet (added by M1-T5 to get past them in the image run; move them
 * to their owner's module when there is one).
 *   A0A94534 jvm_cache_flush (r0 = start, r1 = length): JVM code-cache flush, DESIGN §4.1 / M4 -> __clear_cache. */
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include "hle.h"
#include "log.h"
#include "el71.h"
#include "exthp.h"

/* diagnostics: EL71_JVM_STAT=1 -> top (lr, address, opcode, len) of the cache-flush calls + JVM options at exit */
#define JS 256
static struct { uint32_t lr, a, op, n, cnt; } js[JS];
static int js_on = -1;
static void js_dump(void)
{
    for (int k = 0; k < 40; k++) {
        int b = -1;
        for (int i = 0; i < JS; i++) if (js[i].cnt && (b < 0 || js[i].cnt > js[b].cnt)) b = i;
        if (b < 0) break;
        LOGI("jvm", "flush lr=%08x a=%08x op=%02x n=%u: %u", js[b].lr, js[b].a, js[b].op, js[b].n, js[b].cnt);
        js[b].cnt = 0;
    }
}

/* EL71_JVM_STAT also dumps the CLDC HI option variables (A0C6D884 table) at exit */
extern volatile uint32_t jvm_list_bad;
static void jvm_opts_dump(void)
{
    LOGI("jvm", "jvm_list_find: %u walks stopped at a wild node", jvm_list_bad);
    for (uint32_t e = 0xA0C6D884; e < 0xA0C6DA10; e += 12) {
        uint32_t name = *(volatile uint32_t *)(uintptr_t)(e + 4), var = *(volatile uint32_t *)(uintptr_t)(e + 8);
        LOGI("jvm", "opt %-32s = %d", (const char *)(uintptr_t)name, *(volatile int32_t *)(uintptr_t)var);
    }
}

static uint64_t jf_calls, jf_big, jf_bytes;
static void jf_report(void)
{
    LOGI("jvm", "jvm_cache_flush: %llu calls, %llu with > 8 bytes (%llu bytes flushed)", (unsigned long long)jf_calls,
         (unsigned long long)jf_big, (unsigned long long)jf_bytes);
}
static void hle_jvm_cache_flush(cpu_regs_t *r)
{
    uint32_t a = r->r[0], n = r->r[1];
    if (!jf_calls++) at_exit_hook(jf_report);
    if (n > 8) { jf_big++; jf_bytes += n; }
    if (log_once(0x4A564D0000000000ull)) LOGD("hle", "jvm_cache_flush(%08x, %u) from lr=%08x", a, n, r->r[14]);
    if (js_on < 0) { js_on = getenv("EL71_JVM_STAT") != NULL; if (js_on) { at_exit_hook(js_dump); at_exit_hook(jvm_opts_dump); } }
    if (js_on) {
        uint32_t op = n <= 8 ? *(volatile uint8_t *)(uintptr_t)a : 0x100;
        uint32_t h = ((a * 2654435761u) ^ r->r[14]) % JS;
        for (int i = 0; i < 16; i++, h = (h + 1) % JS) {
            if (!js[h].cnt) { js[h].lr = r->r[14]; js[h].a = a; js[h].op = op; js[h].n = n; js[h].cnt = 1; break; }
            if (js[h].lr == r->r[14] && js[h].a == a) { js[h].cnt++; break; }
        }
    }
    /* bytecode quickening (the resolve handlers of getstatic/invoke* etc. in A0A91000-A0A93000 flush 3-5 bytes at the
     * bcp so that a Jazelle core refetches the rewritten opcode): here bytecodes are only ever read as data (BXJ = BX,
     * never Jazelle state), so there is nothing to flush; JIT code (other callers, larger ranges) still is. */
    if (n <= 8 && r->r[14] - 0xA0A91000u < 0x2000u) return;
    if (n && a + n > a) __builtin___clear_cache((char *)(uintptr_t)a, (char *)(uintptr_t)(a + n));
}
HLE_STUB("jvm_cache_flush", hle_jvm_cache_flush, 0);

/* A00BB740 (r0 = key pointer): linear search of a JVM/MIDP list: node = **(A00BBF34); while node: if
 * node[+8] == *key return node; node = node[+0x14]; return 0.  The firmware walks it through 5 calls per node
 * (A01920F8/A0199C80/A0C1FEA4/A01920CC); under JBenchmark the walk was ~15 % of the guest time.  Direct AAPCS leaf
 * on the guest stack.  A node pointer outside flash/RAM ends the walk (counted in jvm_list_bad). */
volatile uint32_t jvm_list_bad;
static uint32_t jvm_list_find(const volatile uint32_t *key)
{
    uint32_t k = *key;
    uint32_t node = *(volatile uint32_t *)(uintptr_t)*(volatile uint32_t *)0xA00BBF34u;
    while (node) {
        if ((node & 3) || !(node - 0xA0000000u < 0x04000000u || node - 0xA8000000u < 0x06000000u || exthp_owns(node))) {
            jvm_list_bad++;
            return 0;
        }
        const volatile uint32_t *n = (const volatile uint32_t *)(uintptr_t)node;
        if (n[2] == k) return node;
        node = n[5];
    }
    return 0;
}
HLE_STUB("jvm_list_find", jvm_list_find, HLE_DIRECT);

/* A0A1C8A6 (Thumb): fill a triangle for Java Graphics.fillTriangle (and the MIDP drawing queue, caller A0952600):
 * r0 = graphics context g, r1..r3 = x1, y1, x2, [sp] = y2, x3, y3 + 3 pass-through words (colour/surface).
 * The firmware rasterizer keeps its Bresenham edges in int16: dx, dy, 2*dx, 2*dy (A0A1C830).  An edge longer than
 * 16383 px overflows the doubled terms and the scanline walk then never meets its end point: the Java thread spins
 * for minutes in this function calling the clipped-away fillRect (vtable +0x10, A0A1934E) and T_RAP never returns
 * to its message loop -- the whole EL71 freezes (Asphalt 4 at the start of a race draws off-screen road triangles
 * such as (1938,3880) (1938,342) (-27076,3880)).  The stub:
 *   - triangle completely outside the clip rectangle (g+16..g+22, int16 x0,y0,x1,y1 inclusive, as A0A17284 uses it):
 *     return (the original would draw nothing: every span goes through the clipped fillRect);
 *   - all edges <= 16383 px: the original, unchanged (prologue done here, resumes at A0A1C8B4);
 *   - otherwise: the triangle clipped to the clip rectangle (+1 px) in double precision, fan-triangulated, and every
 *     piece drawn by the original (lr = runner slot FT_CONT between the pieces).
 * Counts are logged at exit ("fill triangle: ..."). */
#define FT_ENTRY_RESUME 0xA0A1C8B4u   /* first instruction after the 14-byte Thumb HLE entry (ble) */
#define FT_CONT 497                   /* runner-reserved slot (hle.h 496..511) */
static struct {
    int busy, n, next;
    int32_t v[9][2];
    uint32_t lr, g, sp, saved[3];
} ft;
static uint64_t ft_calls, ft_rejected, ft_split, ft_pieces;

static inline uint32_t gw(uint32_t a) { return *(volatile uint32_t *)(uintptr_t)a; }
static inline void gwset(uint32_t a, uint32_t v) { *(volatile uint32_t *)(uintptr_t)a = v; }
static inline int32_t gh(uint32_t a) { return *(volatile int16_t *)(uintptr_t)a; }

/* enter the original body with its prologue done: push {r0-r7, lr}; sub sp, #116; ldr r4, [sp, #152]; mov r7, r2;
 * mov r5, r3; cmp r2, r4; ldr r6, [sp, #160]; stack args (y2, x3, y3, ...) at r->r[13] */
static void ft_call_orig(cpu_regs_t *r, uint32_t lr)
{
    uint32_t sp = r->r[13] - 36;
    for (int i = 0; i < 8; i++) gwset(sp + 4 * i, r->r[i]);
    gwset(sp + 32, lr);
    sp -= 116;
    r->r[13] = sp;
    r->r[4] = gw(sp + 152);
    r->r[7] = r->r[2];
    r->r[5] = r->r[3];
    r->r[6] = gw(sp + 160);
    uint32_t a = r->r[2], b = r->r[4], d = a - b, f = 0;
    if (d & 0x80000000u) f |= 1u << 31;
    if (!d) f |= 1u << 30;
    if (a >= b) f |= 1u << 29;
    if (((a ^ b) & (a ^ d)) & 0x80000000u) f |= 1u << 28;
    r->cpsr = (r->cpsr & 0x0FFFFFFFu) | f | 0x20u;
    r->r[15] = FT_ENTRY_RESUME | 1u;
}

static int ft_clip(double (*in)[2], int n, int edge, double c)
{
    /* edge 0: x >= c, 1: x <= c, 2: y >= c, 3: y <= c */
    double tmp[9][2];
    int m = 0, k = edge >> 1;
    bool ge = !(edge & 1);
    for (int i = 0; i < n; i++) {
        const double *p = in[i], *q = in[(i + 1) % n];
        bool pin = ge ? p[k] >= c : p[k] <= c, qin = ge ? q[k] >= c : q[k] <= c;
        if (pin && m < 9) { tmp[m][0] = p[0]; tmp[m][1] = p[1]; m++; }
        if (pin != qin && m < 9) {
            double t = (c - p[k]) / (q[k] - p[k]);
            tmp[m][0] = p[0] + t * (q[0] - p[0]);
            tmp[m][1] = p[1] + t * (q[1] - p[1]);
            tmp[m][k] = c;
            m++;
        }
    }
    memcpy(in, tmp, sizeof(double) * 2 * (size_t)m);
    return m;
}

static void ft_next_piece(cpu_regs_t *r)
{
    int i = ft.next++;
    uint32_t sp = ft.sp;
    r->r[0] = ft.g;
    r->r[1] = (uint32_t)ft.v[0][0];
    r->r[2] = (uint32_t)ft.v[0][1];
    r->r[3] = (uint32_t)ft.v[i][0];
    gwset(sp, (uint32_t)ft.v[i][1]);
    gwset(sp + 4, (uint32_t)ft.v[i + 1][0]);
    gwset(sp + 8, (uint32_t)ft.v[i + 1][1]);
    r->r[13] = sp;
    ft_pieces++;
    ft_call_orig(r, hle_slot_addr(FT_CONT));
}

static void hle_ft_cont(cpu_regs_t *r)   /* a piece returned (r4-r7 restored by its pop, sp back at the stack args) */
{
    if (ft.next < ft.n - 1) { ft_next_piece(r); return; }
    for (int i = 0; i < 3; i++) gwset(ft.sp + 4 * i, ft.saved[i]);
    ft.busy = 0;
    r->r[15] = ft.lr;
    r->cpsr = (r->cpsr & ~0x20u) | (ft.lr & 1 ? 0x20u : 0);
}

static void ft_stats(void)
{
    LOGI("hle", "fill triangle: %llu calls, %llu outside the clip, %llu split (edge > 16383 px) into %llu pieces",
         (unsigned long long)ft_calls, (unsigned long long)ft_rejected, (unsigned long long)ft_split,
         (unsigned long long)ft_pieces);
}

static void hle_fill_triangle(cpu_regs_t *r)
{
    static bool init;
    if (!init) {
        init = true;
        hle_bind_fn(FT_CONT, (void *)hle_ft_cont, 0, "<fill triangle piece return>");
        at_exit_hook(ft_stats);
    }
    ft_calls++;
    uint32_t g = r->r[0], sp = r->r[13];
    int32_t x[3] = { (int32_t)r->r[1], (int32_t)r->r[3], (int32_t)gw(sp + 4) };
    int32_t y[3] = { (int32_t)r->r[2], (int32_t)gw(sp), (int32_t)gw(sp + 8) };
    int32_t cx0 = gh(g + 16), cy0 = gh(g + 18), cx1 = gh(g + 20), cy1 = gh(g + 22);
    int32_t mnx = x[0], mxx = x[0], mny = y[0], mxy = y[0];
    for (int i = 1; i < 3; i++) {
        if (x[i] < mnx) mnx = x[i];
        if (x[i] > mxx) mxx = x[i];
        if (y[i] < mny) mny = y[i];
        if (y[i] > mxy) mxy = y[i];
    }
    if (mxx < cx0 || mnx > cx1 || mxy < cy0 || mny > cy1 || cx0 > cx1 || cy0 > cy1) {
        ft_rejected++;
        return;                                   /* pc = lr already */
    }
    if (mxx - mnx <= 16383 && mxy - mny <= 16383) { ft_call_orig(r, r->r[14]); return; }
    if (ft.busy) {                                /* never seen: only the Java thread draws; drop the piece */
        if (log_once(0x4654000000000001ull)) LOGW("hle", "fill triangle: nested oversized triangle dropped");
        return;
    }
    ft_split++;
    double p[9][2] = { { x[0], y[0] }, { x[1], y[1] }, { x[2], y[2] } };
    int n = 3;
    n = ft_clip(p, n, 0, cx0 - 1.0);
    if (n >= 3) n = ft_clip(p, n, 1, cx1 + 1.0);
    if (n >= 3) n = ft_clip(p, n, 2, cy0 - 1.0);
    if (n >= 3) n = ft_clip(p, n, 3, cy1 + 1.0);
    if (n < 3) return;
    for (int i = 0; i < n; i++) {
        ft.v[i][0] = (int32_t)lround(p[i][0]);
        ft.v[i][1] = (int32_t)lround(p[i][1]);
    }
    if (log_once(0x4654000000000000ull))
        LOGI("hle", "fill triangle (%d,%d) (%d,%d) (%d,%d), clip (%d,%d)-(%d,%d): edge > 16383 px (int16 rasterizer "
             "overflow), drawn as %d clipped pieces", x[0], y[0], x[1], y[1], x[2], y[2], cx0, cy0, cx1, cy1, n - 2);
    ft.busy = 1;
    ft.n = n;
    ft.next = 1;
    ft.lr = r->r[14];
    ft.g = g;
    ft.sp = sp;
    for (int i = 0; i < 3; i++) ft.saved[i] = gw(sp + 4 * i);
    ft_next_piece(r);
}
HLE_STUB("java_fill_triangle", hle_fill_triangle, 0);

/* ---- freeUSSD A05C12C8 (Thumb): free the last USSD answer one step later (2026-12-11) ----
 * Firmware use-after-free: the USSD answer viewer's text WSHDR points INTO the USSD buffer *(A8E371A8+8) (no copy).
 * "Delete" -> Yes: the USSD CSM (FUN_a066e86c, event 0x1B -> FUN_a066e5ae -> FUN_a05c1856) calls freeUSSD while the
 * viewer still exists; closing the dialog then refocuses the viewer, whose onFocus (FUN_a0670454) does
 * CutWSTR(text, 0) and copies the text.  On the stock phone the freed block's page usually stays mapped (harmless
 * write into freed memory); with EL71_GSM=hle (no L1/L2/RR allocations in the same pages) the buffer was alone in its
 * VM page, the firmware heap unmapped the page and EL71 stopped with a data abort (PC: CutWSTR+8, lr
 * FUN_a0670454+0x4a, T_MMIMN; phone crash 2026-12-11 18:42).
 * The stub does what freeUSSD does, except that the buffer is freed at the NEXT freeUSSD (next USSD answer / menu /
 * close), when the old viewer is gone: at most one stale buffer (a few hundred bytes) stays allocated. */
#define USSD_G      0xA8E371A8u     /* *(A05C1660): USSD state; +8 = current buffer (byte 0 = type), +0x10 */
#define USSD_STOP5  0xA080027Cu     /* ARM veneer of FUN_a092f630 (called with 0 for type 5) */
#define FW_MFREE    0xA0092F93u
static uint32_t ussd_pending;
static void hle_free_ussd(cpu_regs_t *r)
{
    uint32_t buf = gw(USSD_G + 8);
    uint32_t sp = r->r[13] - 16;
    if (buf) {
        if (*(volatile uint8_t *)(uintptr_t)buf == 5) {
            uint32_t a = 0;
            hle_call_guest(USSD_STOP5, &a, 1, sp);
        }
        uint32_t old = ussd_pending;
        ussd_pending = gw(USSD_G + 8);           /* (FUN_a092f630 does not change it; re-read as the original does) */
        if (old && old != ussd_pending) hle_call_guest(FW_MFREE, &old, 1, sp);
        *(volatile uint32_t *)(uintptr_t)(USSD_G + 8) = 0;
        *(volatile uint32_t *)(uintptr_t)(USSD_G + 0x10) = 0;
        LOGI("hle", "freeUSSD: buffer %08x kept until the next one (freed %08x)", ussd_pending, old);
    }
    r->r[0] = 0;
}
HLE_STUB("ussd_free_late", hle_free_ussd, 0);
