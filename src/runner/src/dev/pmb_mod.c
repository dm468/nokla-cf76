/* dev/pmb_mod.c — CLC/SRC/SRB helpers (pmb_mod.h), ported from pmb887x-emu mod.c (GPL-2.0). */
#include "pmb_mod.h"
#include "irq.h"
#include "log.h"

void pmod_clc_set(pmod_clc_t *c, uint32_t v)
{
    if (v & MOD_CLC_DISR) v |= MOD_CLC_DISS;
    else v &= ~MOD_CLC_DISS;
    c->value = v;
}
void pmod_clc_init(pmod_clc_t *c) { pmod_clc_set(c, 1u << MOD_CLC_RMC_SHIFT); }

/* ---- SRC ---- */
static void line_set(int line, bool lv) { if (line >= 0) irq_set((unsigned)line, lv); }

void pmod_src_init(pmod_src_t *s, int line) { s->line = line; s->level = false; s->value = 0; }

void pmod_src_reset(pmod_src_t *s)
{
    if (s->level) line_set(s->line, false);
    s->value = 0;
    s->level = false;
}

void pmod_src_set(pmod_src_t *s, uint32_t v)
{
    bool req = (s->value & MOD_SRC_SRR) != 0;
    if (v & MOD_SRC_SETR) req = true;
    if (v & MOD_SRC_CLRR) req = false;
    v &= ~(MOD_SRC_SETR | MOD_SRC_CLRR);
    if (req) v |= MOD_SRC_SRR;
    else v &= ~MOD_SRC_SRR;
    s->value = v;
    /* level = pending && enabled (emu raises only on the pending edge with SRE set; enabling SRE later with SRR
     * already set also raises here, which is what the hardware does) */
    bool lv = req && (v & MOD_SRC_SRE);
    if (lv != s->level) { s->level = lv; line_set(s->line, lv); }
}

void pmod_src_update(pmod_src_t *s, uint32_t clear, uint32_t set) { pmod_src_set(s, (s->value & ~clear) | set); }

/* ---- SRB ---- */
static int ident_router(void *o, int ev) { (void)o; return ev; }

void pmod_srb_init(pmod_srb_t *b, const int *lines, int nlines)
{
    if (nlines > 8) die("pmod_srb: too many lines");
    b->lines = lines;
    b->nlines = nlines;
    b->router = ident_router;
    b->router_opaque = b;
    b->on_event = NULL;
    for (int i = 0; i < 8; i++) { b->lstate[i] = false; b->events[i] = 0; }
    b->last = b->imsc = b->ris = b->dmae = 0;
}

void pmod_srb_reset(pmod_srb_t *b)
{
    for (int i = 0; i < b->nlines; i++) {
        if (b->lstate[i]) line_set(b->lines[i], false);
        b->lstate[i] = false;
        b->events[i] = 0;
    }
    b->last = b->imsc = b->ris = b->dmae = 0;
}

static void srb_set_irq(pmod_srb_t *b, int n, int level)
{
    int o = b->router(b->router_opaque, n);
    if (o < 0 || o >= b->nlines) { LOGE("pmod", "srb: event %d routed to bad output %d", n, o); return; }
    if (level) b->events[o] |= 1u << n;
    else b->events[o] &= ~(1u << n);
    bool st = b->events[o] != 0;
    if (st != b->lstate[o]) { b->lstate[o] = st; line_set(b->lines[o], st); }
}

static void srb_set_event(pmod_srb_t *b, int n, int level)
{
    uint32_t m = 1u << n;
    bool on = level != 0, was = (b->last & m) != 0;
    if (on != was) {
        if (on) {
            if (b->imsc & m) { srb_set_irq(b, n, 1); b->last |= m; }
        } else {
            srb_set_irq(b, n, 0);
            b->last &= ~m;
        }
    }
    if (on) b->ris |= m;
    else b->ris &= ~m;
    if (b->on_event) b->on_event(b->event_opaque, n, level);
}

void pmod_srb_set_imsc(pmod_srb_t *b, uint32_t v)
{
    uint32_t dis = b->imsc & ~v, en = v & ~b->imsc;
    b->imsc = v;
    for (int i = 0; i < 32; i++) {
        uint32_t m = 1u << i;
        if ((dis & m) && (b->last & m)) { srb_set_irq(b, i, 0); b->last &= ~m; }
        if ((en & m) && (b->ris & m)) { srb_set_irq(b, i, 1); b->last |= m; }
    }
}

void pmod_srb_set_icr(pmod_srb_t *b, uint32_t v)
{
    for (int i = 0; i < 32; i++) if (v & (1u << i)) srb_set_event(b, i, 0);
}

void pmod_srb_set_isr(pmod_srb_t *b, uint32_t v)
{
    for (int i = 0; i < 32; i++) if (v & (1u << i)) srb_set_event(b, i, 1);
}

/* ---- SRB ext ---- */
void pmod_srb_ext_init(pmod_srb_ext_t *e, pmod_srb_t *parent, uint32_t events)
{
    e->parent = parent;
    e->events = events;
    pmod_srb_ext_reset(e);
}
void pmod_srb_ext_reset(pmod_srb_ext_t *e) { e->ris = 0; e->imsc = 0xFFFFFFFFu; }

void pmod_srb_ext_set_isr(pmod_srb_ext_t *e, uint32_t v)
{
    e->ris |= v;
    if (e->ris & e->imsc) pmod_srb_set_isr(e->parent, e->events);
}

void pmod_srb_ext_set_imsc(pmod_srb_ext_t *e, uint32_t v)
{
    uint32_t en = v & ~e->imsc;
    e->imsc = v;
    if (en) pmod_srb_ext_set_isr(e, e->ris & en);
}

void pmod_srb_ext_set_icr(pmod_srb_ext_t *e, uint32_t v)
{
    e->ris &= ~v;
    if (!(e->ris & e->imsc)) pmod_srb_set_icr(e->parent, e->events);
}
