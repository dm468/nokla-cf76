/* dev/capcom.c — CAPCOM0 F4000000 (IRQ 72/73 T0/T1, 74..81 CC0-7) and CAPCOM1 F4100000 (82/83, 84..91).
 * M1-T5 (DESIGN §4.6, C §3).  Register layout and SRC nodes from pmb887x-emu capcom.c (GPL-2.0); the emu model has
 * no timer logic at all (its update_state is a TODO) and the reference boot works with that.
 * Here T0/T1 additionally run as 16-bit up counters (C166-style CAPCOM): count from TxREL to 0xFFFF, overflow ->
 * Tx_SRC request, reload.  Clock = 26 MHz / RMC >> TxI (TxI = T01CON bits 0-2 / 8-10, timer mode only) — the
 * prescaler law is [I] (service A054CF90..A054D4FC computes 16-bit reloads from 26 MHz with a /8 option), so a
 * firmware timer may run at the wrong rate; overflow events are counted and logged at exit.
 * Compare/capture channels: registers + SRC only (no events). */
#include <stdio.h>
#include <string.h>
#include "dev.h"
#include "log.h"
#include "timers.h"
#include "decode.h"
#include "pmb_mod.h"

#define CC_CLK_HZ 26000000u

typedef struct cctimer {
    bool run;
    uint32_t count;
    uint64_t since;
    htimer_t *ht;
    uint64_t events;
} cctimer_t;

typedef struct capcom {
    const char *name;
    uint32_t base;
    int irq_t0, irq_cc0;
    pmod_clc_t clc;
    uint32_t w[0x40];
    cctimer_t t[2];
    pmod_src_t t_src[2], cc_src[8];
} capcom_t;

static capcom_t cc[2] = {
    { .name = "capcom0", .base = PMB8876_CAPCOM0_BASE, .irq_t0 = PMB8876_CAPCOM0_T0_IRQ, .irq_cc0 = PMB8876_CAPCOM0_CC0_IRQ },
    { .name = "capcom1", .base = PMB8876_CAPCOM1_BASE, .irq_t0 = PMB8876_CAPCOM1_T0_IRQ, .irq_cc0 = PMB8876_CAPCOM1_CC0_IRQ },
};

static uint32_t t01con(capcom_t *c) { return c->w[CAPCOM_T01CON / 4]; }
static uint32_t rel(capcom_t *c, int i) { return c->w[(i ? CAPCOM_T1REL : CAPCOM_T0REL) / 4] & 0xFFFF; }

static uint32_t tfreq(capcom_t *c, int i)
{
    uint32_t rmc = pmod_clc_rmc(&c->clc), con = t01con(c) >> (i * 8);
    if (!rmc || !pmod_clc_enabled(&c->clc) || (con & CAPCOM_T01CON_T0M)) return 0;
    return (CC_CLK_HZ / rmc) >> (con & 7);
}

static uint64_t ticks_since(capcom_t *c, int i)
{
    cctimer_t *t = &c->t[i];
    uint32_t f = tfreq(c, i);
    if (!t->run || !f) return 0;
    uint64_t ns = host_now_ns() - t->since;
    return (ns / 1000000000u) * f + (ns % 1000000000u) * f / 1000000000u;
}

static uint32_t cur(capcom_t *c, int i)
{
    cctimer_t *t = &c->t[i];
    uint64_t d = ticks_since(c, i);
    if (!d) return t->count;
    uint64_t to_ovf = 0x10000 - t->count;
    if (d < to_ovf) return t->count + (uint32_t)d;
    uint32_t per = 0x10000 - rel(c, i);
    return rel(c, i) + (uint32_t)((d - to_ovf) % per);
}

static void schedule(capcom_t *c, int i)
{
    cctimer_t *t = &c->t[i];
    uint32_t f = tfreq(c, i);
    if (!t->run || !f) { htimer_stop(t->ht); return; }
    uint64_t ticks = 0x10000 - (t->count & 0xFFFF);
    htimer_mod(t->ht, t->since + ticks * 1000000000ull / f + 1);
}

static void resync(capcom_t *c, int i)
{
    c->t[i].count = cur(c, i);
    c->t[i].since = host_now_ns();
}

static void ovf_cb(void *o)
{
    cctimer_t *t = o;
    for (int k = 0; k < 2; k++)
        for (int i = 0; i < 2; i++)
            if (&cc[k].t[i] == t) {
                capcom_t *c = &cc[k];
                if (!t->run) return;
                t->events++;
                t->count = rel(c, i);
                t->since = host_now_ns();
                pmod_src_update(&c->t_src[i], 0, MOD_SRC_SETR);
                schedule(c, i);
                return;
            }
}

static uint32_t cc_read(void *o, uint32_t off, unsigned size)
{
    capcom_t *c = o;
    uint32_t a = off & ~3u, v;
    switch (a) {
    case CAPCOM_CLC: v = pmod_clc_get(&c->clc); break;
    case CAPCOM_ID: v = 0x00005000; break;
    case CAPCOM_T0: v = cur(c, 0); break;
    case CAPCOM_T1: v = cur(c, 1); break;
    case CAPCOM_T0_SRC: v = pmod_src_get(&c->t_src[0]); break;
    case CAPCOM_T1_SRC: v = pmod_src_get(&c->t_src[1]); break;
    default:
        if (a >= CAPCOM_CC7_SRC && a <= CAPCOM_CC0_SRC) v = pmod_src_get(&c->cc_src[(CAPCOM_CC0_SRC - a) / 4]);
        else v = c->w[(a / 4) & 0x3F];
    }
    return pmod_rd_sub(v, off, size);
}

static void cc_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    capcom_t *c = o;
    uint32_t a = off & ~3u;
    uint32_t v = pmod_wr_sub(cc_read(o, a, 4), off, val, size);
    switch (a) {
    case CAPCOM_CLC:
        resync(c, 0); resync(c, 1);
        pmod_clc_set(&c->clc, v);
        schedule(c, 0); schedule(c, 1);
        return;
    case CAPCOM_ID: return;
    case CAPCOM_T0: case CAPCOM_T1: {
        int i = a == CAPCOM_T1;
        c->t[i].count = v & 0xFFFF;
        c->t[i].since = host_now_ns();
        schedule(c, i);
        return;
    }
    case CAPCOM_T01CON: {
        resync(c, 0); resync(c, 1);
        c->w[a / 4] = v;
        for (int i = 0; i < 2; i++) {
            bool run = v & (i ? CAPCOM_T01CON_T1R : CAPCOM_T01CON_T0R);
            if (run && !c->t[i].run) c->t[i].since = host_now_ns();
            c->t[i].run = run;
            schedule(c, i);
        }
        LOGD(c->name, "T01CON <- %08x pc=%08x", v, bus_cur_pc);
        return;
    }
    case CAPCOM_T0_SRC: pmod_src_set(&c->t_src[0], v); return;
    case CAPCOM_T1_SRC: pmod_src_set(&c->t_src[1], v); return;
    default:
        if (a >= CAPCOM_CC7_SRC && a <= CAPCOM_CC0_SRC) { pmod_src_set(&c->cc_src[(CAPCOM_CC0_SRC - a) / 4], v); return; }
        c->w[(a / 4) & 0x3F] = v;
        if (a == CAPCOM_T0REL || a == CAPCOM_T1REL) schedule(c, a == CAPCOM_T1REL);
    }
}

static const mmio_ops_t cc_ops = { cc_read, cc_write };

static void cc_reset(void)
{
    for (int k = 0; k < 2; k++) {
        capcom_t *c = &cc[k];
        pmod_clc_init(&c->clc);
        memset(c->w, 0, sizeof c->w);
        for (int i = 0; i < 2; i++) { htimer_stop(c->t[i].ht); c->t[i].run = false; c->t[i].count = 0; pmod_src_reset(&c->t_src[i]); }
        for (int i = 0; i < 8; i++) pmod_src_reset(&c->cc_src[i]);
    }
}

static int cc_init(void)
{
    static const char *tn[2][2] = { { "capcom0-t0", "capcom0-t1" }, { "capcom1-t0", "capcom1-t1" } };
    for (int k = 0; k < 2; k++) {
        capcom_t *c = &cc[k];
        for (int i = 0; i < 2; i++) {
            pmod_src_init(&c->t_src[i], c->irq_t0 + i);
            c->t[i].ht = htimer_new(tn[k][i], ovf_cb, &c->t[i]);
        }
        for (int i = 0; i < 8; i++) pmod_src_init(&c->cc_src[i], c->irq_cc0 + i);
    }
    cc_reset();
    for (int k = 0; k < 2; k++)
        if (mmio_map(cc[k].base, 0x100, &cc_ops, &cc[k], cc[k].name)) return -1;
    return 0;
}

static void cc_fini(void)
{
    for (int k = 0; k < 2; k++)
        if (cc[k].t[0].events || cc[k].t[1].events)
            LOGI(cc[k].name, "T0 overflows %llu, T1 overflows %llu", (unsigned long long)cc[k].t[0].events,
                 (unsigned long long)cc[k].t[1].events);
}

EL71_DEVICE(capcom, .init = cc_init, .reset = cc_reset, .fini = cc_fini, .prio = 40);
