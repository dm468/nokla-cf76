/* pmb_mod.h — common PMB887x module register helpers (port of pmb887x-emu mod.c, GPL-2.0):
 *   CLC  (clock control: DISR/DISS, RMC divider),
 *   SRC  (one service request node: SRE enable, SRR status, SETR/CLRR write-only; drives one VIC line),
 *   SRB  (service request block: IMSC/RIS/MIS/ICR/ISR with a router event -> one of n VIC lines),
 *   SRB ext (sub-status registers such as I2C PIRQSS/ERRIRQSS that feed one SRB event).
 * Lines are VIC numbers (irq.h); level semantics: line high while the request is pending and enabled.
 * Any device model may use these (names prefixed pmod_ to avoid clashes).  Thread F only. */
#pragma once
#include "el71.h"
#include "cpu_regs.h"

/* ---- CLC ---- */
typedef struct { uint32_t value; } pmod_clc_t;
void     pmod_clc_init(pmod_clc_t *c);                 /* RMC=1, enabled */
void     pmod_clc_set(pmod_clc_t *c, uint32_t v);      /* DISS follows DISR */
static inline uint32_t pmod_clc_get(const pmod_clc_t *c) { return c->value; }
static inline uint32_t pmod_clc_rmc(const pmod_clc_t *c) { return (c->value & MOD_CLC_RMC) >> MOD_CLC_RMC_SHIFT; }
static inline bool     pmod_clc_enabled(const pmod_clc_t *c) { return !(c->value & MOD_CLC_DISR); }

/* ---- SRC ---- */
typedef struct {
    uint32_t value;
    int line;          /* VIC line, -1 = none */
    bool level;
} pmod_src_t;
void     pmod_src_init(pmod_src_t *s, int line);
void     pmod_src_reset(pmod_src_t *s);
void     pmod_src_set(pmod_src_t *s, uint32_t v);      /* register write semantics (SETR/CLRR) */
void     pmod_src_update(pmod_src_t *s, uint32_t clear, uint32_t set);
static inline uint32_t pmod_src_get(const pmod_src_t *s) { return s->value; }
static inline void pmod_src_trigger(pmod_src_t *s) { pmod_src_update(s, 0, MOD_SRC_SETR); }

/* ---- SRB ---- */
typedef struct pmod_srb {
    const int *lines;  /* VIC line per router output */
    int nlines;
    bool lstate[8];
    uint32_t events[8];
    uint32_t last, imsc, ris, dmae;
    int (*router)(void *opaque, int event);     /* event bit -> output index (default: identity) */
    void *router_opaque;
    void (*on_event)(void *opaque, int event, int level);
    void *event_opaque;
} pmod_srb_t;
void     pmod_srb_init(pmod_srb_t *b, const int *lines, int nlines);
void     pmod_srb_reset(pmod_srb_t *b);
void     pmod_srb_set_imsc(pmod_srb_t *b, uint32_t v);
void     pmod_srb_set_icr(pmod_srb_t *b, uint32_t v);
void     pmod_srb_set_isr(pmod_srb_t *b, uint32_t v);
static inline uint32_t pmod_srb_imsc(const pmod_srb_t *b) { return b->imsc; }
static inline uint32_t pmod_srb_ris(const pmod_srb_t *b) { return b->ris; }
static inline uint32_t pmod_srb_mis(const pmod_srb_t *b) { return b->ris & b->imsc; }

typedef struct {
    pmod_srb_t *parent;
    uint32_t events;   /* parent event mask raised while (ris & imsc) != 0 */
    uint32_t imsc, ris;
} pmod_srb_ext_t;
void     pmod_srb_ext_init(pmod_srb_ext_t *e, pmod_srb_t *parent, uint32_t events);
void     pmod_srb_ext_reset(pmod_srb_ext_t *e);
void     pmod_srb_ext_set_imsc(pmod_srb_ext_t *e, uint32_t v);
void     pmod_srb_ext_set_icr(pmod_srb_ext_t *e, uint32_t v);
void     pmod_srb_ext_set_isr(pmod_srb_ext_t *e, uint32_t v);
static inline uint32_t pmod_srb_ext_mis(const pmod_srb_ext_t *e) { return e->ris & e->imsc; }

/* sub-word access helpers for register files accessed with size 1/2 */
static inline uint32_t pmod_rd_sub(uint32_t word, uint32_t off, unsigned size)
{
    return size == 4 ? word : (word >> ((off & 3) * 8)) & (size == 2 ? 0xFFFFu : 0xFFu);
}
static inline uint32_t pmod_wr_sub(uint32_t word, uint32_t off, uint32_t val, unsigned size)
{
    if (size == 4) return val;
    unsigned sh = (off & 3) * 8;
    uint32_t m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
    return (word & ~m) | ((val << sh) & m);
}
