/* dev/gptu.c — GPTU0 F4900000 (IRQ 92..99) and GPTU1 F4A00000 (IRQ 100..107), only the modes the firmware uses.
 * M1-T5 (DESIGN §4.6, C §6).  Register layout from pmb887x-emu gptu.c / gen cpu_regs.h (GPL-2.0).
 *
 * Firmware "TM" service on GPTU1 (A00A3554 init, A00A3660 load, A00A35E0/3620 run/stop, ISR A00A37A4 for
 * IRQ 100/101/102; FFS "FmActiveTimer" 1 ms periodic):
 *   CLC 0x134 (RMC 1), T01IRS 0x5077FCFC (T0/T1 = 32-bit concatenated A..D), T2CON 0x104 (T2A count down, one-shot),
 *   SRSEL 0x7EC, T0DCBA/T0RDCBA = T1DCBA/T1RDCBA = -period (count up to overflow, reload), T2 = period,
 *   T012RUN: T0 bits 0-3, T1 bits 4-7, T2A SETR/CLRR bits 9/10 (status bit 8), T2B 13/14 (status 12),
 *   period ticks = us * 26 -> counter clock 26 MHz / RMC.
 * Model: T0 / T1 = 32-bit up counters, overflow -> service request, reload from T0RDCBA / T1RDCBA;
 *        T2 (32-bit, T2A run bit) counts down (T2CON bit 2) to 0 or up to overflow; one-shot (bit 8) stops it.
 *        Service requests: T0 -> SRC7, T1 -> SRC6, T2 -> SRC5 (the SRSEL routing the firmware programs; other
 *        SRSEL values are logged once).  Split 8/16-bit modes, capture, external inputs: not modelled (logged). */
#include <stdio.h>
#include <string.h>
#include "dev.h"
#include "irq.h"
#include "log.h"
#include "timers.h"
#include "decode.h"
#include "pmb_mod.h"
#include "sysregs.h"

#define GPTU_CLK_HZ 26000000u     /* see header: the firmware's period unit is 26 ticks per us */
#define T0_CONCAT_MASK 0xFCu      /* T01IRS T0B/C/D INS = 3 (concatenate) */
#define TM_CHAN_BASE 0xA8D94BF4u  /* sw45 TM service channel table (diagnostics only) */

typedef struct gtimer {
    bool run;
    uint32_t count, reload;      /* count at 'since' */
    uint64_t since;
    htimer_t *ht;
    int src;                     /* SRC index raised on overflow/underflow */
    uint64_t events;
} gtimer_t;

typedef struct gptu {
    const char *name;
    uint32_t base;
    int irq0;                    /* line of SRC7 */
    pmod_clc_t clc;
    uint32_t w[0x40];
    uint32_t run_reg;
    gtimer_t t[3];               /* T0, T1, T2 */
    pmod_src_t src[8];
} gptu_t;

static gptu_t gptu[2] = {
    { .name = "gptu0", .base = PMB8876_GPTU0_BASE, .irq0 = PMB8876_GPTU0_SRC7_IRQ },
    { .name = "gptu1", .base = PMB8876_GPTU1_BASE, .irq0 = PMB8876_GPTU1_SRC7_IRQ },
};

static uint32_t freq(gptu_t *g)
{
    uint32_t rmc = pmod_clc_rmc(&g->clc);
    return rmc && pmod_clc_enabled(&g->clc) ? GPTU_CLK_HZ / rmc : 0;
}

static uint64_t ticks_since(gptu_t *g, gtimer_t *t)
{
    uint32_t f = freq(g);
    if (!t->run || !f) return 0;
    uint64_t ns = host_now_ns() - t->since;
    return (ns / 1000000000u) * f + (ns % 1000000000u) * f / 1000000000u;
}

static bool t2_down(gptu_t *g) { return g->w[GPTU_T2CON / 4] & GPTU_T2CON_T2ACDIR_COUNT_DOWN; }
static bool t2_oneshot(gptu_t *g) { return g->w[GPTU_T2CON / 4] & GPTU_T2CON_T2ACOS; }

/* current counter value (does not change state) */
static uint32_t cur_count(gptu_t *g, int i)
{
    gtimer_t *t = &g->t[i];
    uint64_t d = ticks_since(g, t);
    if (!d) return t->count;
    if (i == 2 && t2_down(g)) {
        if (d <= t->count) return t->count - (uint32_t)d;
        return 0;   /* the expiry callback reloads / stops; reads in between see 0 */
    }
    uint64_t to_ovf = 0x100000000ull - t->count;
    if (d < to_ovf) return t->count + (uint32_t)d;
    uint64_t per = 0x100000000ull - t->reload;
    return t->reload + (uint32_t)((d - to_ovf) % per);
}

/* ticks until the next overflow/underflow event from the current state */
static void schedule(gptu_t *g, int i)
{
    gtimer_t *t = &g->t[i];
    uint32_t f = freq(g);
    if (!t->run || !f) { htimer_stop(t->ht); return; }
    uint64_t ticks = (i == 2 && t2_down(g)) ? (uint64_t)t->count : 0x100000000ull - t->count;
    if (!ticks) ticks = (i == 2 && t2_down(g)) ? 0x100000000ull : 1;
    uint64_t ns = (ticks / f) * 1000000000ull + (ticks % f) * 1000000000ull / f;
    if (!ns) ns = 1;
    htimer_mod(t->ht, t->since + ns);
}

static void sync_timer(gptu_t *g, int i)   /* fold elapsed ticks into count/since */
{
    gtimer_t *t = &g->t[i];
    if (t->run) t->count = cur_count(g, i);
    t->since = host_now_ns();
}

static void set_run(gptu_t *g, int i, bool run)
{
    gtimer_t *t = &g->t[i];
    if (run == t->run) return;
    sync_timer(g, i);
    t->run = run;
    t->since = host_now_ns();
    schedule(g, i);
}

static void expire_cb(void *o)
{
    gtimer_t *t = o;
    gptu_t *g = NULL;
    int i = 0;
    for (int k = 0; k < 2 && !g; k++)
        for (int j = 0; j < 3; j++) if (&gptu[k].t[j] == t) { g = &gptu[k]; i = j; break; }
    if (!g || !t->run) return;
    t->events++;
    t->since = host_now_ns();
    if (i == 2) {
        t->count = t2_down(g) ? g->w[GPTU_T2RC0 / 4] : g->w[GPTU_T2RC0 / 4];
        if (t2_oneshot(g)) {
            t->run = false;
            g->run_reg &= ~GPTU_T012RUN_T2ARUN;
            t->count = 0;
        }
    } else t->count = t->reload;
    pmod_src_update(&g->src[t->src], 0, MOD_SRC_SETR);
    if (g == &gptu[1] && (t->events <= 3 || log_level >= LOG_TRACE)) {
        /* firmware TM service (A00A3804): channel blocks at A8D94BF4 + 44*ch, +0x10 = client callback */
        uint32_t cb = *(volatile uint32_t *)(uintptr_t)(TM_CHAN_BASE + 44u * i + 0x10);
        LOGD(g->name, "T%d event #%llu -> SRC%d (TM channel %d callback %08x)", i, (unsigned long long)t->events, t->src, i, cb);
    }
    schedule(g, i);
}

static void check_modes(gptu_t *g)
{
    uint32_t irs = g->w[GPTU_T01IRS / 4], srsel = g->w[GPTU_SRSEL / 4];
    if (((irs & 0xFF) != T0_CONCAT_MASK || ((irs >> 8) & 0xFF) != T0_CONCAT_MASK) && (irs & 0xFFFF) &&
        log_once(0x4750000000000000ull | (uint64_t)g->base << 8 | 1))
        LOGW(g->name, "T01IRS %08x: only 32-bit concatenated T0/T1 are modelled (pc=%08x)", irs, bus_cur_pc);
    if (srsel && srsel != 0x7EC && log_once(0x4750000000000000ull | (uint64_t)g->base << 8 | 2))
        LOGW(g->name, "SRSEL %08x: routing modelled as T0->SRC7, T1->SRC6, T2->SRC5 (pc=%08x)", srsel, bus_cur_pc);
}

static uint32_t gptu_read(void *o, uint32_t off, unsigned size)
{
    gptu_t *g = o;
    uint32_t a = off & ~3u, v;
    switch (a) {
    case GPTU_CLC: v = pmod_clc_get(&g->clc); break;
    case GPTU_ID: v = 0x0001C001; break;
    case GPTU_T0DCBA: v = cur_count(g, 0); break;
    case GPTU_T1DCBA: v = cur_count(g, 1); break;
    case GPTU_T0RDCBA: v = g->t[0].reload; break;
    case GPTU_T1RDCBA: v = g->t[1].reload; break;
    case GPTU_T2: v = cur_count(g, 2); break;
    case GPTU_T012RUN: v = g->run_reg; break;
    case GPTU_SRC0: case GPTU_SRC1: case GPTU_SRC2: case GPTU_SRC3:
    case GPTU_SRC4: case GPTU_SRC5: case GPTU_SRC6: case GPTU_SRC7:
        v = pmod_src_get(&g->src[(a - GPTU_SRC0) / 4]);
        break;
    default: v = g->w[(a / 4) & 0x3F]; break;
    }
    return pmod_rd_sub(v, off, size);
}

static void gptu_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    gptu_t *g = o;
    uint32_t a = off & ~3u;
    uint32_t v = pmod_wr_sub(gptu_read(o, a, 4), off, val, size);
    switch (a) {
    case GPTU_CLC: {
        for (int i = 0; i < 3; i++) sync_timer(g, i);
        pmod_clc_set(&g->clc, v);
        for (int i = 0; i < 3; i++) schedule(g, i);
        return;
    }
    case GPTU_ID: return;
    case GPTU_T0DCBA: case GPTU_T1DCBA: case GPTU_T2: {
        int i = a == GPTU_T0DCBA ? 0 : a == GPTU_T1DCBA ? 1 : 2;
        g->t[i].count = v;
        g->t[i].since = host_now_ns();
        LOGD(g->name, "T%d <- %08x (%s %.1f us) pc=%08x", i, v, i == 2 ? "down" : "up",
             (i == 2 ? (double)v : 4294967296.0 - v) * 1e6 / (freq(g) ? freq(g) : GPTU_CLK_HZ), bus_cur_pc);
        schedule(g, i);
        return;
    }
    case GPTU_T0RDCBA: g->t[0].reload = v; return;
    case GPTU_T1RDCBA: g->t[1].reload = v; return;
    case GPTU_T012RUN: {
        uint32_t r = (g->run_reg & (GPTU_T012RUN_T2ARUN | GPTU_T012RUN_T2BRUN)) | (v & 0xFF);
        if (v & GPTU_T012RUN_T2ASETR) r |= GPTU_T012RUN_T2ARUN;
        if (v & GPTU_T012RUN_T2ACLRR) r &= ~GPTU_T012RUN_T2ARUN;
        if (v & GPTU_T012RUN_T2BSETR) r |= GPTU_T012RUN_T2BRUN;
        if (v & GPTU_T012RUN_T2BCLRR) r &= ~GPTU_T012RUN_T2BRUN;
        g->run_reg = r;
        check_modes(g);
        set_run(g, 0, r & GPTU_T012RUN_T0ARUN);
        set_run(g, 1, r & GPTU_T012RUN_T1ARUN);
        set_run(g, 2, r & GPTU_T012RUN_T2ARUN);
        LOGD(g->name, "RUN <- %04x -> %04x (CLC %x) pc=%08x", v, r, pmod_clc_get(&g->clc), bus_cur_pc);
        return;
    }
    case GPTU_SRC0: case GPTU_SRC1: case GPTU_SRC2: case GPTU_SRC3:
    case GPTU_SRC4: case GPTU_SRC5: case GPTU_SRC6: case GPTU_SRC7:
        pmod_src_set(&g->src[(a - GPTU_SRC0) / 4], v);
        return;
    default:
        g->w[(a / 4) & 0x3F] = v;
        if (a == GPTU_T2CON || a == GPTU_T2RC0) schedule(g, 2);
        return;
    }
}

static const mmio_ops_t gptu_ops = { gptu_read, gptu_write };

static void gptu_reset(void)
{
    for (int k = 0; k < 2; k++) {
        gptu_t *g = &gptu[k];
        pmod_clc_init(&g->clc);
        memset(g->w, 0, sizeof g->w);
        g->run_reg = 0;
        for (int i = 0; i < 3; i++) {
            htimer_stop(g->t[i].ht);
            g->t[i].run = false;
            g->t[i].count = g->t[i].reload = 0;
        }
        for (int i = 0; i < 8; i++) pmod_src_reset(&g->src[i]);
    }
}

static int gptu_init(void)
{
    static const char *tn[2][3] = { { "gptu0-t0", "gptu0-t1", "gptu0-t2" }, { "gptu1-t0", "gptu1-t1", "gptu1-t2" } };
    for (int k = 0; k < 2; k++) {
        gptu_t *g = &gptu[k];
        for (int i = 0; i < 8; i++) pmod_src_init(&g->src[i], g->irq0 + (7 - i));   /* SRC7 = irq0 ... SRC0 = irq0+7 */
        for (int i = 0; i < 3; i++) {
            g->t[i].ht = htimer_new(tn[k][i], expire_cb, &g->t[i]);
            g->t[i].src = 7 - i;
        }
    }
    gptu_reset();
    for (int k = 0; k < 2; k++)
        if (mmio_map(gptu[k].base, 0x100, &gptu_ops, &gptu[k], gptu[k].name)) return -1;
    return 0;
}

static void gptu_fini(void)
{
    for (int k = 0; k < 2; k++) {
        gptu_t *g = &gptu[k];
        if (g->t[0].events || g->t[1].events || g->t[2].events)
            LOGI(g->name, "timer events: T0 %llu, T1 %llu, T2 %llu", (unsigned long long)g->t[0].events,
                 (unsigned long long)g->t[1].events, (unsigned long long)g->t[2].events);
    }
}

EL71_DEVICE(gptu, .init = gptu_init, .reset = gptu_reset, .fini = gptu_fini, .prio = 40);
