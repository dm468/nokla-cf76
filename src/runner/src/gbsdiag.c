/* gbsdiag.c — diagnostics of the firmware's GBS message pool (2026-12-07, crash "HLE-SExit at A009429A").
 * A009425C (Thumb) allocates every GBS message (timer expiries, GBS_SendMessage) from the pool A8DF6108 through
 * the bucket allocator A00930CA; when the pool is empty it formats "%d %04Xh %d %04Xh %d" and stops with SExit.
 * Pool (A00930CA): +24 bucket array (44 B each: +4 block size, +20 free list, +28 allocations), +28 u16 buckets,
 * +2A u16 largest size, +30 bytes in use, +2C peak bytes, +38 blocks in use, +34 peak blocks, +3C bucket overflows,
 * +40 size -> bucket table.  Block header (12 B): +0 pool, +4 size, +8 0x83 = in use, +9 bucket, +A u16 cepid of
 * the allocating GBS process; a message is header + 0x18 B (+8 flags, +C/+E/+10/+12 u16) + body.
 * gbs_pool_line() goes into the 5 s monitor line; gbs_pool_census() (at a guest STOP) scans SDRAM for blocks of the
 * pool in use and prints the biggest (allocator, message) groups: who fills the pool. */
#include <stdio.h>
#include <string.h>
#include "el71.h"
#include "mem.h"
#include "log.h"
#include "gbsdiag.h"
void gbs_probe_dump(int lvl);

#define GBS_POOL 0xA8DF6108u

static uint32_t rd32(uint32_t a) { return mem_readable(a, 4) ? *(volatile uint32_t *)(uintptr_t)a : 0; }
static uint32_t rd16(uint32_t a) { return mem_readable(a, 2) ? *(volatile uint16_t *)(uintptr_t)a : 0; }

unsigned gbs_pool_in_use(void) { return mem_readable(GBS_POOL, 0x44) ? rd32(GBS_POOL + 0x38) : 0; }

int gbs_pool_line(char *buf, size_t n)
{
    if (!mem_readable(GBS_POOL, 0x44)) { if (n) buf[0] = 0; return 0; }
    return snprintf(buf, n, "; GBS msg pool %u blocks (peak %u), %u B (peak %u), overflows %u",
                    rd32(GBS_POOL + 0x38), rd32(GBS_POOL + 0x34), rd32(GBS_POOL + 0x30), rd32(GBS_POOL + 0x2C),
                    rd32(GBS_POOL + 0x3C));
}

#define CN 512
static struct { uint32_t cepid, flags, w10, body0, body4, n; } cn[CN];

void gbs_pool_census(int lvl)
{
    if (!mem_readable(GBS_POOL, 0x44)) return;
    char line[160];
    gbs_pool_line(line, sizeof line);
    log_msg(lvl, "gbs", "pool %08x%s", GBS_POOL, line);
    uint32_t nb = rd16(GBS_POOL + 0x28), barr = rd32(GBS_POOL + 0x24);
    for (uint32_t i = 0; i < nb && i < 32; i++) {
        uint32_t b = barr + i * 44, fl = 0;
        for (uint32_t p = rd32(b + 20); p && fl < 100000; p = rd32(p)) fl++;
        log_msg(lvl, "gbs", "  bucket %u: size %u, free %u, allocations %u", i, rd32(b + 4), fl, rd32(b + 28));
    }
    memset(cn, 0, sizeof cn);
    unsigned total = 0, dropped = 0;
    for (uint32_t pg = 0xA8000000u; pg < 0xAE000000u; pg += 0x1000) {
        if (!mem_readable(pg, 0x1000)) continue;
        for (uint32_t a = pg; a < pg + 0x1000 - 12; a += 4) {
            const volatile uint32_t *h = (const volatile uint32_t *)(uintptr_t)a;
            if (h[0] != GBS_POOL || (h[2] & 0xFF) != 0x83) continue;
            uint32_t m = a + 12, body = m + 0x18;
            uint32_t cep = h[2] >> 16, flags = rd32(m + 8), w10 = rd32(m + 0x10), b0 = rd32(body), b4 = rd32(body + 4);
            total++;
            uint32_t k = (cep * 31 + flags * 17 + w10 * 7 + (b0 >> 2)) % CN, j = 0;
            for (; j < CN; j++, k = (k + 1) % CN) {
                if (!cn[k].n) { cn[k].cepid = cep; cn[k].flags = flags; cn[k].w10 = w10; cn[k].body0 = b0; cn[k].body4 = b4; }
                if (cn[k].cepid == cep && cn[k].flags == flags && cn[k].w10 == w10 && cn[k].body0 == b0) { cn[k].n++; break; }
            }
            if (j == CN) dropped++;
        }
    }
    log_msg(lvl, "gbs", "census: %u blocks of the pool in use found in SDRAM%s", total, dropped ? " (table full)" : "");
    for (int t = 0; t < 16; t++) {
        int b = -1;
        for (int i = 0; i < CN; i++) if (cn[i].n && (b < 0 || cn[i].n > cn[b].n)) b = i;
        if (b < 0) break;
        log_msg(lvl, "gbs", "  %6u x cepid %04x flags %08x w10 %08x body %08x %08x", cn[b].n, cn[b].cepid, cn[b].flags,
                cn[b].w10, cn[b].body0, cn[b].body4);
        cn[b].n = 0;
    }
    gbs_probe_dump(lvl);
}

/* ---- debug probe (only bound by a debug hle.tsv row: "A051EF08 A 490 lcdq_probe - e5d50001"): the display
 * process 9500's message-0x1843 step (A051EE6C handler, at the state switch): ldrb r0, [r5, #1]; ldr r4, =0x1843.
 * Records (time, state, ring rd/wr, sender word of the message block, pool blocks) in a ring, dumped at STOP. ---- */
#include "hle.h"
#include "timers.h"
#define PN 2048
static struct { uint32_t t_us, st, rd, wr, snd, pool; } pr[PN];
static unsigned pn;
void gbs_probe_dump(int lvl)
{
    if (!pn) return;
    unsigned n = pn < PN ? pn : PN;
    log_msg(lvl, "gbs", "lcdq probe: %u steps, last %u:", pn, n);
    for (unsigned i = pn - n; i < pn; i++) {
        unsigned k = i % PN;
        log_msg(lvl, "gbs", "  lcdq %10u us st %2u rd %2u wr %2u snd %08x pool %u", pr[k].t_us, pr[k].st, pr[k].rd,
                pr[k].wr, pr[k].snd, pr[k].pool);
    }
}
static void hle_lcdq_probe(cpu_regs_t *r)
{
    uint32_t r5 = r->r[5], msg = r->r[4];
    unsigned k = pn++ % PN;
    pr[k].t_us = (uint32_t)(host_now_ns() / 1000);
    pr[k].st = *(volatile uint8_t *)(uintptr_t)(r5 + 1);
    pr[k].rd = rd32(r5 + 0x28);
    pr[k].wr = rd32(r5 + 0x24);
    pr[k].snd = rd32(msg - 0x24 + 8);
    pr[k].pool = gbs_pool_in_use();
    r->r[0] = pr[k].st;
    r->r[4] = 0x1843;
    r->r[15] = 0xA051EF10u;
}
HLE_STUB("lcdq_probe", hle_lcdq_probe, 0);
