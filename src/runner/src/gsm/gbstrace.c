/* gsm/gbstrace.c — GBS message tracer for the MMI <-> protocol-stack boundary (research, docs/GSM-HLE.md).
 *
 * patches/hle.tsv slot 303 (a direct jump into the host, no kernel trap) hooks the firmware's PostMsg FUN_a0094480(msg **holder) (Thumb, every GBS message goes through it:
 * GBS_SendMessage, the stack's own primitive senders, timers; NOT the L3 uplink, see the doc).  Message header (FUN_a0091766): +8 flags
 * (prio << 8 | type), +C u16 destination cepid, +E u16 source cepid, +10 u16 message id, +14 u16 body length,
 * body at +18.
 * EL71_GBS_TRACE=1 logs messages between a protocol-stack process and any other group (the boundary),
 * =2 every message with a stack process on one side (also stack-internal: MSM<->CC, MM<->RR) except L1 chatter
 * and the SIM manager 406E, =3 everything.  Off (0) the hook only replays the entry.
 * Replaced entry (12 bytes): push {r4-r7,lr}; sub sp,#0x14; adds r4,r0,#0; add r0,sp,#4; movs r1,#0; movs r2,#0
 * -> resume at A009448C (Thumb). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "mem.h"
#include "log.h"
#include "gsmhle.h"

#define POSTMSG_RESUME 0xA009448Du

static int trace_mode = -1;

static uint32_t rd32(uint32_t a) { return mem_readable(a, 4) ? *(volatile uint32_t *)(uintptr_t)a : 0; }
static uint32_t rd16(uint32_t a) { return mem_readable(a, 2) ? *(volatile uint16_t *)(uintptr_t)a : 0; }

/* protocol-stack processes of group 0x40 (T_ICL0), from the live process table (docs/GSM-HLE.md §2) */
static int gbs_cep_is_ps(unsigned c)
{
    if ((c >> 8) != 0x40) return 0;
    c &= 0xFF;
    return (c >= 0x40 && c <= 0x7F) || c == 0x93 || (c >= 0xBA && c <= 0xC6) || c == 0x0A ||
           c == 0x02 || c == 0x04 || c == 0x06 || c == 0x08 || c == 0x0C || c == 0x16 || c == 0x1B;
}

static int noisy(unsigned src, unsigned dst)
{   /* L1 / AFC / AGC / APC / L2 chatter among themselves */
    unsigned a = src & 0xFFFF, b = dst & 0xFFFF;
    int la = (a >> 8) == 0x40 && (a & 0xFF) < 0x40, lb = (b >> 8) == 0x40 && (b & 0xFF) < 0x40;
    return la && lb;
}

static void gbstrace_msg(const char *tag, uint32_t m)
{
    unsigned dst = rd16(m + 0xC), src = rd16(m + 0xE), id = rd16(m + 0x10), len = rd16(m + 0x14);
    uint32_t fl = rd32(m + 8);
    char hex[3 * 64 + 1], *p = hex;
    unsigned n = len > 64 ? 64 : len;
    hex[0] = 0;
    for (unsigned i = 0; i < n; i++) p += sprintf(p, "%02x%s", mem_readable(m + 0x18 + i, 1) ? *(volatile uint8_t *)(uintptr_t)(m + 0x18 + i) : 0, (i & 3) == 3 ? " " : "");
    LOGI("gbs", "%s %04x>%04x msg %04x len %u fl %x: %s", tag, src, dst, id, len, fl & 0xFFFF, hex);
    /* body words are often pointers to the primitive (Infineon SAP signals): show what they point to */
    for (unsigned k = 0; k < 3 && 4 * k + 4 <= len; k++) {
        uint32_t q = rd32(m + 0x18 + 4 * k);
        if (q < 0xA8000000u || q >= 0xAE000000u || !mem_readable(q, 64)) continue;
        p = hex;
        for (unsigned i = 0; i < 64; i++) p += sprintf(p, "%02x%s", *(volatile uint8_t *)(uintptr_t)(q + i), (i & 3) == 3 ? " " : "");
        LOGI("gbs", "     w%u *%08x: %s", k, q, hex);
    }
}

/* research: MM's view of the serving cell (A8EA3FDC block: +8 / +C cell record pointers, accessors A0CE97B4..) */
static void peek_one(const char *tag, uint32_t a, unsigned n)
{
    char hex[3 * 64 + 1], *p = hex;
    if (a < 0xA8000000u || !mem_readable(a, n)) return;
    for (unsigned i = 0; i < n; i++) p += sprintf(p, "%02x%s", *(volatile uint8_t *)(uintptr_t)(a + i), (i & 3) == 3 ? " " : "");
    LOGI("gbs", "     %s %08x: %s", tag, a, hex);
}
static void peek_mm(void)
{
    peek_one("mmblk", 0xA8EA3FC8u, 64);
    peek_one("cell+8", rd32(0xA8EA3FE4u), 64);
    if (rd32(0xA8EA3FE8u) != rd32(0xA8EA3FE4u)) peek_one("cell+C", rd32(0xA8EA3FE8u), 64);
    peek_one("rrst", 0xA8EFA8E4u, 4);
    peek_one("mmst", 0xA8EFA85Cu, 4);
    peek_one("mmsub", 0xA8EFA850u, 4);
    peek_one("rrcell", 0xA8EFA7E4u, 64);
}

static void hle_gbs_post(cpu_regs_t *r)
{
    if (trace_mode < 0) { const char *e = getenv("EL71_GBS_TRACE"); trace_mode = e ? atoi(e) : 0; }
    uint32_t holder = r->r[0];
    uint32_t m = rd32(holder);
    if (m) {
        unsigned dst = rd16(m + 0xC), src = rd16(m + 0xE);
        if (trace_mode == 3 || (trace_mode == 2 && (gbs_cep_is_ps(src) || gbs_cep_is_ps(dst)) && !noisy(src, dst) &&
                                src != 0x406e && dst != 0x406e && src != 0xc0ff) ||
            (trace_mode == 1 && gbs_cep_is_ps(src) != gbs_cep_is_ps(dst)))
            gbstrace_msg("post", m);
        if (trace_mode >= 2 && (dst == 0x4070 || src == 0x4070)) peek_one("l2if", 0xA8F370D8u, 32);
        if (trace_mode >= 2 && src == 0x406a && (rd32(m + 0x1C) == 0xA8F3897Cu || rd32(m + 0x18) == 0xA8F3897Cu)) {
            peek_one("dldesc", 0xA8F3897Cu, 48);
            peek_one("dlbuf", rd32(0xA8F3897Cu + 0x10), 48);
        }
        if (trace_mode >= 2 && ((src == 0x4065 && dst == 0x4064) || (src == 0x4064 && dst == 0x4065))) peek_mm();
        if (gsmhle_on()) gsmhle_post(m, src, dst);       /* may take it (destination rewritten, freed by PostMsg) */
    }
    /* replay the 12 replaced bytes, continue in Thumb at +12 */
    uint32_t sp = r->r[13];
    const uint32_t regs[5] = { r->r[4], r->r[5], r->r[6], r->r[7], r->r[14] };
    sp -= 20;
    for (int i = 0; i < 5; i++) *(volatile uint32_t *)(uintptr_t)(sp + 4 * i) = regs[i];
    sp -= 0x14;
    r->r[13] = sp;
    r->r[4] = r->r[0];
    r->r[0] = sp + 4;
    r->r[1] = 0;
    r->r[2] = 0;
    r->cpsr = (r->cpsr & ~0xF0000000u) | 0x40000000u;   /* movs #0: Z */
    r->cpsr |= 0x20u;
    r->r[15] = POSTMSG_RESUME;
}
HLE_STUB("gbs_post", hle_gbs_post, 0);
