/* gsm/gsmhle.c — EL71_GSM=hle: the firmware's RR, L2 and L1 never run; a host RR answers MM/CC/SS/SMS at the RR
 * service access point (docs/GSM-HLE.md §4, §6).  Work in progress: this file is the message plumbing.
 *
 * Interception: every GBS message goes through PostMsg (hook gsm/gbstrace.c, hle.tsv slot 303).  Messages addressed
 * to RR (4065..406A), L2 (400A) or the L1 group (4002..4040) are copied here and their destination is rewritten to a
 * cepid that does not exist (40FE): PostMsg then frees them itself (A00960F0 finds no process -> A0094364 logs it in
 * the GBS lost-message ring, A009432E frees).  So RR/L2/L1 never get a message, never start the L1, and the TPU
 * carries only the OS tick.
 * Injection: host -> firmware messages are queued and posted with the firmware's own GBS_SendMessage A0091EAA from
 * HISR context (documented as safe, D-nucleus-hle §2.1).  The HISR is H_GSMFRM (the L1 frame HISR, unused in this
 * mode): its entry is replaced by runner slot GSMHLE_SLOT_HISR, and the OS-tick hook's L1 call *(0x81AF0) by slot
 * GSMHLE_SLOT_TICK, which only activates that HISR when something is queued.  Source cepid of injected messages =
 * FFFF (HISR), as for every message the firmware posts from interrupt level. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "hle.h"
#include "mem.h"
#include "log.h"
#include "nucleus.h"
#include "gsmhle.h"
#include "simcard.h"
#include "modem.h"

#define GBS_ALLOC       0xA0091767u        /* FUN_a0091766(&holder, dst, src, msg, prio) -> body (Thumb) */
#define GBS_POST        0xA0094481u        /* PostMsg FUN_a0094480(&holder) (Thumb) */
#define L1_TICK_PTR     0x00081AF0u        /* tick hook: blx *(0x81AF0) */
#define L1_TICK_FN      0xA0984EAFu
#define GSMFRM_HCB      0xAD012954u        /* HISR "H_GSMFRM" (checked by name) */
#define GSMFRM_ENTRY    0xA0984F93u
#define DEAD_CEPID      0x40FEu

static struct {
    int on;                 /* -1 = not read yet */
    bool hooked;
    pthread_mutex_t mu;
    struct { uint16_t dst, src; uint32_t msg; uint32_t w[3]; } q[64];
    unsigned qh, qt;
    unsigned swallowed, injected;
} H = { .on = -1, .mu = PTHREAD_MUTEX_INITIALIZER };

static uint32_t rd32(uint32_t a) { return mem_readable(a, 4) ? *(volatile uint32_t *)(uintptr_t)a : 0; }
static void wr32(uint32_t a, uint32_t v) { if (mem_readable(a, 4)) *(volatile uint32_t *)(uintptr_t)a = v; }
static uint32_t rd16(uint32_t a) { return mem_readable(a, 2) ? *(volatile uint16_t *)(uintptr_t)a : 0; }
static void wr16(uint32_t a, uint16_t v) { if (mem_readable(a, 2)) *(volatile uint16_t *)(uintptr_t)a = v; }

bool gsmhle_on(void)
{
    if (H.on < 0) {
        /* the GSM of EL71 (docs/GSM-HLE.md): on with a virtual card or the modem bridge, unless EL71_GSM=off */
        const char *e = getenv("EL71_GSM");
        H.on = !(e && !strcmp(e, "off")) && (simcard_present() || (modem_opt && strcmp(modem_opt, "off")));
        if (H.on) LOGI("gsmhle", "GSM: RR/L2/L1 are not run, host RR at the RR SAP (EL71_GSM=off: stock stack, no network)");
    }
    return H.on;
}

/* cepids of the processes the HLE replaces: L1 group (4002 L1_STARTBIT, 4004 GPRS_BLOCKMAN, 4006 AFC, 4008 APC,
 * 400C AGC, 4016 FC_REGEL, 401B GMEAS, 402D/4030 L1 trace, 4040 L1_STATE_MACHINE), 400A GSM_LAYER2, RR 4065..406A,
 * GPRS radio side 40BE MAC, 40BF/40C0 RLC, 40C1 GRR, 40C2 GRR_NB (GMM 40C5 and above stay) */
bool gsmhle_is_replaced(unsigned c)
{
    static const uint8_t rep[] = { 0x02, 0x04, 0x06, 0x08, 0x0A, 0x0C, 0x16, 0x1B, 0x2D, 0x30, 0x40,
                                   0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0xBE, 0xBF, 0xC0, 0xC1, 0xC2 };
    if ((c >> 8) != 0x40) return false;
    for (unsigned i = 0; i < sizeof rep; i++) if ((c & 0xFF) == rep[i]) return true;
    return false;
}

/* ---- injection ---- */
void gsmhle_send(uint16_t src, uint16_t dst, uint16_t id, unsigned prio, uint32_t w0, uint32_t w1, uint32_t w2)
{
    pthread_mutex_lock(&H.mu);
    unsigned n = (H.qt - H.qh) & 63;
    if (n == 63) { pthread_mutex_unlock(&H.mu); LOGW("gsmhle", "inject queue full, %04x msg %04x dropped", dst, id); return; }
    H.q[H.qt].dst = dst; H.q[H.qt].src = src; H.q[H.qt].msg = id | (uint32_t)prio << 28;
    H.q[H.qt].w[0] = w0; H.q[H.qt].w[1] = w1; H.q[H.qt].w[2] = w2;
    H.qt = (H.qt + 1) & 63;
    pthread_mutex_unlock(&H.mu);
}

static bool queue_pop(uint16_t *dst, uint16_t *src, uint32_t *msg, uint32_t w[3])
{
    pthread_mutex_lock(&H.mu);
    bool ok = H.qh != H.qt;
    if (ok) { *dst = H.q[H.qh].dst; *src = H.q[H.qh].src; *msg = H.q[H.qh].msg; memcpy(w, H.q[H.qh].w, 12); H.qh = (H.qh + 1) & 63; }
    pthread_mutex_unlock(&H.mu);
    return ok;
}

/* slot GSMHLE_SLOT_TICK: replaces the L1 call of the OS tick (IRQ context) */
static void hle_tick(cpu_regs_t *r)
{
    gsmrr_tick();
    if (H.qh != H.qt) nu_activate_hisr(GSMFRM_HCB);
    r->r[15] = r->r[14];
}

/* slot GSMHLE_SLOT_HISR: H_GSMFRM entry, drains the injection queue: the firmware's allocator FUN_a0091766 (so the
 * source cepid is the one RR would use) + PostMsg */
static void hle_hisr(cpu_regs_t *r)
{
    uint16_t dst, src; uint32_t msg, w[3];
    while (queue_pop(&dst, &src, &msg, w)) {
        uint32_t sp = (r->r[13] - 64) & ~7u, holder = sp + 8;
        wr32(sp, msg >> 28);                             /* 5th argument: priority */
        wr32(holder, 0);
        const uint32_t a[4] = { holder, dst, src, msg & 0xFFFF };
        uint32_t body = hle_call_guest(GBS_ALLOC, a, 4, sp);
        if (!body || !mem_readable(body, 12)) { LOGE("gsmhle", "message allocation failed (%04x)", dst); break; }
        wr32(body, w[0]); wr32(body + 4, w[1]); wr32(body + 8, w[2]);
        const uint32_t b[1] = { holder };
        hle_call_guest(GBS_POST, b, 1, sp);
        H.injected++;
        LOGD("gsmhle", "%04x -> %04x msg %04x {%08x %08x %08x}", src, dst, msg & 0xFFFF, w[0], w[1], w[2]);
    }
    r->r[15] = r->r[14];
}

static void install(void)
{
    char nm[9] = { 0 };
    for (int i = 0; i < 8; i++) nm[i] = mem_readable(GSMFRM_HCB + 0x10 + i, 1) ? *(volatile char *)(uintptr_t)(GSMFRM_HCB + 0x10 + i) : 0;
    if (rd32(L1_TICK_PTR) != L1_TICK_FN || strcmp(nm, "H_GSMFRM") || rd32(GSMFRM_HCB + TC_HISR_ENTRY) != GSMFRM_ENTRY)
        return;                                          /* not created yet */
    hle_bind_fn(GSMHLE_SLOT_TICK, (void *)hle_tick, 0, "gsmhle_tick");
    hle_bind_fn(GSMHLE_SLOT_HISR, (void *)hle_hisr, 0, "gsmhle_hisr");
    wr32(L1_TICK_PTR, HLE_SLOT_ADDR(GSMHLE_SLOT_TICK));
    wr32(GSMFRM_HCB + TC_HISR_ENTRY, HLE_SLOT_ADDR(GSMHLE_SLOT_HISR));
    H.hooked = true;
    LOGI("gsmhle", "L1 frame tick and H_GSMFRM replaced (injection path ready)");
}

/* PostMsg hook (process or HISR context, thread F): returns true if the message was taken */
bool gsmhle_post(uint32_t m, unsigned src, unsigned dst)
{
    if (!H.hooked) install();
    if (!gsmhle_is_replaced(dst)) {
        gsmrr_observe(m, src, dst);
        return false;
    }
    uint32_t w[3] = { rd32(m + 0x18), rd32(m + 0x1C), rd32(m + 0x20) };
    unsigned id = rd16(m + 0x10), len = rd16(m + 0x14);
    H.swallowed++;
    wr16(m + 0xC, DEAD_CEPID);
    gsmrr_rx(src, dst, id, len, w);
    return true;
}

void gsmhle_stats(int lvl)
{
    if (H.on > 0)
        log_msg(lvl, "gsmhle", "messages to RR/L2/L1 taken %u, injected %u, hooked %s", H.swallowed, H.injected,
                H.hooked ? "yes" : "NO");
}

/* hle.tsv slot 304: the L2 request entry FUN_a0d43f8e(req) that MM/CC/SS/SMS call directly (not a GBS message):
 * req = {u8 kind (3/4 = data), u8 sapi (0, 7 = SAPI 3), u16, u32 buffer, u8 length}.  EL71_GSM=hle: data goes to the
 * host RR (gsmrr_uplink), every other kind is ignored (there is no L2).  Otherwise the replaced 14 bytes are
 * replayed: push {r3-r7,lr}; adds r5,r0,#0; ldrb r0,[r0]; ldr r2,=[A0D44184]; ldr r4,=[A0D441A8]; subs r2,#8;
 * strb r0,[r2] -> continue at A0D43F9C (Thumb). */
static bool take_dl_req(cpu_regs_t *r);
static void hle_dl_req(cpu_regs_t *r)
{
    uint32_t q = r->r[0];
    if (take_dl_req(r)) return;
    uint32_t sp = r->r[13] - 24;
    const uint32_t regs[6] = { r->r[3], r->r[4], r->r[5], r->r[6], r->r[7], r->r[14] };
    for (int i = 0; i < 6; i++) wr32(sp + 4 * i, regs[i]);
    r->r[13] = sp;
    r->r[5] = q;
    r->r[0] = mem_readable(q, 1) ? *(volatile uint8_t *)(uintptr_t)q : 0;
    r->r[2] = rd32(0xA0D44184u) - 8;
    r->r[4] = rd32(0xA0D441A8u);
    if (mem_readable(r->r[2], 1)) *(volatile uint8_t *)(uintptr_t)r->r[2] = (uint8_t)r->r[0];
    r->cpsr |= 0x20u;
    r->r[15] = 0xA0D43F9Du;
}
HLE_STUB("gsm_dl_req", hle_dl_req, 0);

/* hle.tsv slot 305: A0D440AA, a second copy of the L2 request function (SMS_L2IF uses it for SAPI 3): same
 * request layout.  Replay of its 14 bytes: push {r3-r7,lr}; adds r4,r0,#0; ldrb r0,[r0]; ldr r2,=[A0D44184];
 * ldr r5,=[A0D441A8]; subs r2,#8; strb r0,[r2] -> A0D440B8 */
static void hle_dl_req2(cpu_regs_t *r)
{
    uint32_t q = r->r[0];
    if (take_dl_req(r)) return;
    uint32_t sp = r->r[13] - 24;
    const uint32_t regs[6] = { r->r[3], r->r[4], r->r[5], r->r[6], r->r[7], r->r[14] };
    for (int i = 0; i < 6; i++) wr32(sp + 4 * i, regs[i]);
    r->r[13] = sp;
    r->r[4] = q;
    r->r[0] = mem_readable(q, 1) ? *(volatile uint8_t *)(uintptr_t)q : 0;
    r->r[2] = rd32(0xA0D44184u) - 8;
    r->r[5] = rd32(0xA0D441A8u);
    if (mem_readable(r->r[2], 1)) *(volatile uint8_t *)(uintptr_t)r->r[2] = (uint8_t)r->r[0];
    r->cpsr |= 0x20u;
    r->r[15] = 0xA0D440B9u;
}
HLE_STUB("gsm_dl_req2", hle_dl_req2, 0);

/* EL71_GSM=hle: the request goes to the host RR, the firmware's L2 never runs */
static bool take_dl_req(cpu_regs_t *r)
{
    uint32_t q = r->r[0];
    if (gsmhle_on()) {
        uint8_t kind = mem_readable(q, 12) ? *(volatile uint8_t *)(uintptr_t)q : 0xFF;
        uint8_t sapi = mem_readable(q, 12) ? *(volatile uint8_t *)(uintptr_t)(q + 1) : 0;
        uint32_t buf = rd32(q + 4);
        unsigned len = mem_readable(q + 8, 1) ? *(volatile uint8_t *)(uintptr_t)(q + 8) : 0;
        if ((kind == 3 || kind == 4) && len && mem_readable(buf, len)) {
            uint8_t m[256];
            for (unsigned i = 0; i < len; i++) m[i] = *(volatile uint8_t *)(uintptr_t)(buf + i);
            gsmrr_uplink(kind, sapi, m, len);
        } else gsmrr_l2_other(kind, sapi);
        r->r[0] = 0;
        r->r[15] = r->r[14];
        return true;
    }
    return false;
}
