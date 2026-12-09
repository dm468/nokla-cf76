/* teak_jit_arm.h — block JIT Teak -> ARM A32 for the Teak interpreter (el71-native --dsp=lle).
 * Included at the end of teak_interp.c (uses its static helpers); GPL-2.0-or-later like the rest of src/dsplle/.
 *
 * Unit of translation = the interpreter's block (decode_block/prepare_block: same boundaries, so interrupts are
 * sampled and peripherals clocked at the same points).  Translated: "simple" blocks (straight line, optionally
 * ending in a branch/call/return) and repeat blocks ([rep, X] or a resumed [X]).  Every other block shape runs in
 * the interpreter.  Inside a translated block each instruction is either native ARM code (hot classes) or a call
 * to the interpreter's exec_insn() for that one instruction (tj_fallback), so coverage is total and correctness
 * of the rare classes is the interpreter's.  The per-block prologue/epilogue (cycle budget, repeat stop, block
 * repeat bookkeeping) stays in C and is shared with execute_block().
 *
 * Native code keeps no Teak state in host registers between instructions; it loads/stores teak_state_t.  Speed
 * comes from: no dispatch/decoding, operands as constants, page-table data access inline (MMIO -> out-of-line
 * call of the interpreter's slow path with the same cycle/access numbers), and dead-flag elimination (fz fm fn fe
 * fv fc0 are stored only if some later instruction of the block may read them before they are overwritten; at
 * block exits and at every possible early exit all flags are live).
 *
 * Cache: direct-mapped table keyed like prepare_block_cached (pc, program context, repeat/block-repeat state) plus
 * per-256-word program page generations (teak_tcg_invalidate_program* bump them), so a program write drops only
 * the blocks on that page.  The instruction records are copied into the entry (stable for fallback calls).
 *
 * Modes (EL71_DSP_JIT): 0 = interpreter only, 1 = JIT (default when compiled in), diff = run every translated
 * block in the interpreter AND the JIT from the same state, compare registers / flags / cycle bookkeeping / data
 * writes / MMIO accesses, keep the interpreter's result, log mismatches (dsp-jit: DIFF ...).
 */
#if defined(__arm__) && !defined(TEAK_JIT_DISABLE)
#define TEAK_JIT 1
#include <sys/mman.h>
#include <stdio.h>
#include <stdlib.h>
#include "teak_jit_emit.h"

#define TJ_OFF(f)	((int32_t) offsetof(teak_tcg_core_t, f))
#define TJ_S(f)	TJ_OFF(state.f)

#define RCORE	R4
#define RRD	R5
#define RFLAT	R6	/* el71-native round 8: core->jit_flat (was the write page table; that is now reached through r4) */

#define FZ	1U
#define FM	2U
#define FN	4U
#define FE	8U
#define FV	16U
#define FC	32U
#define FALL	63U

#define TJ_HASH	32768U
#define TJ_HOT	2
#define TJ_CODE_BYTES	(8U << 20)

typedef int (*tj_fn_t)(teak_tcg_core_t *core);
typedef struct tk_kernel_t tk_kernel_t;	/* teak_kernels.h */
static tk_kernel_t *tk_match(teak_tcg_core_t *core, const iblock_t *b, uint32_t *delta);
static int tk_call(teak_tcg_core_t *core, tk_kernel_t *k, uint32_t delta);

typedef struct tj_entry_t {
	uint32_t pc, ctx, end, start;
	uint8_t repeat, lp, bcn, ps;	/* ps: product shift guard (0xFF none) */
	uint32_t ggen, gen0, gen1;
	uint16_t page0, page1;
	tj_fn_t code;
	void *chain_entry;	/* entry point for chained jumps (after the prologue), NULL if not chainable into */
	void *body_entry;	/* el71-native: the body itself (chained jumps from a block that vouches for the guards) */
	uint8_t gmask;	/* guards (1 << TJ_G_*) checked at entry, their translation-time values: */
	bool keeps_modes;	/* the block changes no guarded field (so its guards still hold at its end) */
	uint16_t gval[8];
	uint32_t runs, bails;
	tk_kernel_t *kern;	/* a C kernel runs this block (teak_kernels.h), NULL: the translated code */
	uint32_t kdelta;
	iblock_t blk;
	teak_insn_t insn[];	/* blk.instruction_count copies (the entry is allocated to size) */
} tj_entry_t;

/* chained links: a translated block jumps straight into the next one's code (tj_compile, "chain tail") */
typedef struct tj_link_t {
	uint32_t epoch;	/* == tj_epoch when valid */
	uint32_t ctx;	/* program_context it was linked under */
	void *code;	/* successor chain entry */
	uint32_t pc;	/* successor pc (constant per link, or the last one seen for a dynamic link) */
	uint32_t dynamic;	/* the block's successor is computed (return): pc is compared at run time */
	struct tj_entry_t *target;	/* the linked translation (selective unlinking) */
	struct tj_entry_t *owner;	/* the block whose chain tail this link belongs to */
	/* keyed links (a tail whose block may change the block-repeat / repeat state): the successor translation's key
	 * lp | bcn << 8 (repeat 0, no fetch split) and, with lp, its block-repeat end / start and where they live */
	uint32_t key, kend, kstart;
	int32_t endoff;	/* offset of state.block_repeat_end[slot] in the core, 0: lp == 0 */
	uint16_t slots, rr;	/* el71-native: head of a static group (same pc, one slot per program context): slots, next
				 * slot to replace */
} tj_link_t;
#define TJ_SCTX	2	/* program contexts remembered per static successor (a fixed-region block jumping into banked ROM) */
#define TJ_MAX_LINKS	(1U << 17)
#define TJ_DYN	16	/* targets remembered by a dynamic (return) link: slot = TJ_DYN_HASH(pc) (el71-native) */
#define TJ_DYN_WAYS	4	/* a target lives in the group of TJ_DYN_WAYS slots at TJ_DYN_HASH(pc) */
#define TJ_DYN_HASH(pc)	(((pc) ^ (pc) >> 5 ^ (pc) >> 10) & (TJ_DYN - TJ_DYN_WAYS))
static tj_link_t *tj_links;
static unsigned tj_nlinks;
static tj_link_t *tj_want_link;	/* set by a chain tail that found its link invalid */
static uint32_t tj_links_epoch;	/* tj_epoch when the links were last known valid (else they are cleared from C) */
static uint32_t tj_links_pepoch;	/* tj_pepoch when the links into stale program pages were last cut */
static uint64_t tj_links_made;
#define TJ_L1	256U
static tj_entry_t *tj_l1[TJ_L1];
static unsigned tj_l1_slot[TJ_L1];
static bool tj_chain_on;

int teak_jit_mode = -1;	/* -1 not yet read, 0 off, 1 on, 2 diff */
static bool tj_force_fallback;	/* EL71_DSP_JIT_NONATIVE=1: every instruction through tj_fallback (debug) */
static FILE *tj_map_file, *tj_code_file;
static tj_entry_t *tj_tab[TJ_HASH];
static uint8_t tj_hits[TJ_HASH];
static uint8_t tj_nojit[TJ_HASH];	/* 1: the block at this hash slot was found untranslatable (cleared on flush) */
static uint32_t tj_nojit_pc[TJ_HASH];
static uint64_t tj_owner;
static uint32_t *tj_code;
static size_t tj_code_used;	/* words */
uint64_t teak_jit_rc_stats[8];	/* register cache (translation time): loads forwarded, dead stores, write-backs, fails;
				 * unlink passes (tj_try), program word invalidations */
uint64_t teak_jit_stats[12];	/* runs, compiles, flushes, bails, build failures, diff checks, diff mismatches, fallback
				 * sites, stale drops, hash replacements, nojit skips */


/* register cache (teak_jit_emit.h): the Teak registers and flags native code works on; none of them is touched by
 * the C slow paths of data accesses (tj_slow_read / tj_slow_write) */
static bool tj_rc_field(int32_t off, unsigned size) {
	static const struct { int32_t off, size; } fields[] = {
		{ TJ_S(a), 16 }, { TJ_S(b), 16 }, { TJ_S(p), 8 }, { TJ_S(r), 16 }, { TJ_S(x), 4 }, { TJ_S(y), 4 },
		{ TJ_S(sp), 2 }, { TJ_S(shift_value), 2 }, { TJ_S(fz), TJ_S(fr) + 1 - TJ_S(fz) },
		{ TJ_S(sat), TJ_S(s) + 1 - TJ_S(sat) }, { TJ_S(page), 1 }, { TJ_S(product_extension), 2 },
	};
	if (off < 0 || (size != 1 && size != 4 && off > 255) || off > 4095)
		return false;
	for (unsigned k = 0; k < ARRAY_SIZE(fields); k++)
		if (off >= fields[k].off && off + (int32_t) size <= fields[k].off + fields[k].size)
			return true;
	return false;
}
static bool tj_rc_enabled = true;	/* EL71_DSP_JIT_RC=0: off (A/B tests) */
static bool tj_flat_on = true;	/* EL71_DSP_JIT_FLAT=0: every data access through the page tables (as round 7) */
static uint64_t tj_flat_reads, tj_flat_writes;	/* translated fast-path accesses (statistics: sites) */
/* rd = data_map.jit_write[ridx] (ridx: page index; rd may be ridx); through r4 (r6 is the flat base) */
static void tj_wtab(int rd, int ridx) {
	uint32_t q = (uint32_t) TJ_OFF(data_map.jit_write) / 4;
	int src = ridx;
	while (q != 0) {
		int sh = __builtin_ctz(q) & ~1;
		uint32_t chunk = q & (0xFFU << sh);
		tj_dpi(DP_ADD, 0, rd, src, chunk);
		src = rd;
		q -= chunk;
	}
	tj_mov(rd, src);
	tj_ldr_rs(rd, RCORE, rd, 2);
}
/* the flat layout core->jit_flat describes, checked page by page */
static uintptr_t tj_flat_compute(const teak_tcg_core_t *core) {
	const teak_data_map_t *m = &core->data_map;
	const uint16_t *b = m->read_pages[TEAK_DATA_SPACE_ALL][0];
	if (b == NULL)
		return 0;
	for (uint32_t pg = 0; pg < 0x80; pg++) {
		const uint16_t *h = b + pg * TEAK_DATA_PAGE_WORDS;
		if (m->read_pages[TEAK_DATA_SPACE_ALL][pg] != h || m->read_pages[TEAK_DATA_SPACE_XZ][pg] != h ||
			m->write_pages[pg] != h || m->jit_read[TEAK_DATA_SPACE_XZ][pg] != (uintptr_t) b ||
			m->jit_read[TEAK_DATA_SPACE_ALL][pg] != (uintptr_t) b || m->jit_write[pg] != (uintptr_t) b)
			return 0;
	}
	for (uint32_t pg = 0xEC; pg < 0x100; pg++)
		if (m->read_pages[TEAK_DATA_SPACE_Y][pg] != b + pg * TEAK_DATA_PAGE_WORDS ||
			m->jit_read[TEAK_DATA_SPACE_Y][pg] != (uintptr_t) b)
			return 0;
	return (uintptr_t) b;
}
static bool tj_xs_on = true;	/* EL71_DSP_JIT_XS=0: request-check exits flush the register cache inline (as round 7) */

/* ---------------------------------------------------------------------------------------------- runtime helpers */
uint32_t teak_jit_slow_pg[2][256];	/* slow-path data accesses of translated code by page (statistics) */
uint32_t teak_jit_slow_pc[2][1024];	/* ... by pc (hashed: low 10 bits), with the last pc seen */
uint32_t teak_jit_slow_pcv[2][1024];
static inline void tj_slow_count(int w, uint32_t address, uint32_t pc) {
	teak_jit_slow_pg[w][(address >> 8) & 255]++;
	teak_jit_slow_pc[w][pc & 1023]++;
	teak_jit_slow_pcv[w][pc & 1023] = pc | (address & 0xFFFFU) << 16;
}
static uint32_t tj_slow_read(teak_tcg_core_t *core, uint32_t address, uint32_t packed, uint32_t space) {
	tj_slow_count(0, address, packed & 0xFFFFU);
	ix_t x = { .core = core, .s = &core->state, .pc = packed & 0xFFFFU, .cycle = packed >> 16 & 0xFFU,
		.access = packed >> 24 };
	return dread_space(&x, address, (teak_data_space_t) space);
}

static void tj_slow_write(teak_tcg_core_t *core, uint32_t address, uint32_t value, uint32_t packed) {
	tj_slow_count(1, address, packed & 0xFFFFU);
	ix_t x = { .core = core, .s = &core->state, .pc = packed & 0xFFFFU, .cycle = packed >> 16 & 0xFFU,
		.access = packed >> 24 };
	dwrite(&x, address, (uint16_t) value);
	core->jit_wexit = qatomic_read(&core->state.exit_request) | qatomic_read(&core->state.interrupt_request);
}

uint64_t teak_jit_interp_blocks;	/* blocks the interpreter ran in JIT mode, by (hashed) pc */
uint32_t teak_jit_interp_pcs[1024], teak_jit_interp_hist[1024];
uint32_t teak_jit_fb_ops[128];
uint32_t teak_jit_fb_regs[2][64];	/* fallbacks of mov #imm, REG / alb REG by register code (statistics) */	/* fallback executions by opcode (dumped by dev/dsp_lle.c) */
static void tj_fallback(teak_tcg_core_t *core, const teak_insn_t *in, uint32_t cycle) {
	ix_t x = { .core = core, .s = &core->state, .pc = in->address, .cycle = cycle, .access = 0 };
	teak_jit_fb_ops[in->opcode & 127]++;
	if (in->opcode == TEAK_OP_MOV_IMM_REGISTER || in->opcode == TEAK_OP_ALB_REGISTER)
		teak_jit_fb_regs[in->opcode == TEAK_OP_ALB_REGISTER][in->register_code & 63]++;
	core->state.pc = in->address;
	exec_insn(&x, in);
	core->jit_wexit = qatomic_read(&core->state.exit_request) | qatomic_read(&core->state.interrupt_request);
}

static uint32_t tj_check_requests(teak_tcg_core_t *core) {
	return tj_requests(&core->state);
}

static uint32_t tj_reg_read_c(teak_tcg_core_t *core, uint32_t reg) {
	return tcg_mov_read_register(core, &core->state, (uint8_t) reg);
}
static void tj_reg_write_c(teak_tcg_core_t *core, uint32_t reg, uint32_t value) {
	tcg_write_register(core, &core->state, (uint8_t) reg, (uint16_t) value);
}
/* alb on a status / config register (st0..st2, cfgi, cfgj): alb_register's non-plain path without exec_insn */
static void tj_alb_reg_c(teak_tcg_core_t *core, uint32_t reg, uint32_t mask_op) {
	teak_state_t *s = &core->state;
	teak_alb_operation_t op = (teak_alb_operation_t) (mask_op >> 16);
	uint16_t value = tcg_read_register(core, s, (uint8_t) reg);
	uint16_t result = tcg_alb_result(s, op, value, (uint16_t) mask_op);
	if (tcg_alb_modifies_operand(op))
		tcg_write_register(core, s, (uint8_t) reg, result);
}

/* ---------------------------------------------------------------------------------------------- compile context */
enum { SLOW_READ, SLOW_WRITE, SLOW_READ_T, SLOW_WRITE_T };	/* _T: page table first, then C (flat fast path missed) */
typedef struct tj_slow_t {
	uint32_t *site, *resume;
	uint8_t kind, ra, rv, space;
	uint32_t packed;
} tj_slow_t;

typedef struct tj_exit_t {
	uint32_t *site;
	uint32_t next_pc, adjust;
	uint8_t ndirty;	/* el71-native (EL71_DSP_JIT_XS): register-cache stores done by the exit stub, not inline */
	tj_rc_ent_t dirty[TJ_RC_N];
} tj_exit_t;

typedef struct tj_ctx_t {
	teak_tcg_core_t *core;
	iblock_t *blk;
	const teak_insn_t *in;
	uint32_t i, access, n;
	int ps;	/* known product shift, -1 unknown */
	bool ps_entry_used;	/* a native instruction used the product shift seen at translation time */
	bool ps_entry;	/* ps is still the entry value */
	bool mode_known;	/* sat/sata/modulo/step fields still have their translation-time (guarded) values */
	int32_t rep_step;	/* rep fill fast path: address step */
	bool rep_modulo;	/* ... with modulo addressing (rep_mod) */
	teak_modulo_step_t rep_mod;
	uint32_t guards;	/* TJ_G_* fields the code relies on: checked at block entry */
	bool diff;
	bool flat;	/* core->jit_flat fast paths (r6) */
	tj_slow_t slow[256];
	unsigned nslow;
	tj_exit_t exits[TEAK_TCG_MAX_BLOCK_INSTRUCTIONS];
	unsigned nexits;
	uint32_t *ret_sites[8];
	unsigned nret;
	unsigned fallbacks;
} tj_ctx_t;

/* entry guards: a translation may assume these state fields keep their translation-time values */
enum { TJ_G_PS, TJ_G_SAT, TJ_G_SATA, TJ_G_MEN, TJ_G_STEPI, TJ_G_STEPJ, TJ_G_MODI, TJ_G_MODJ, TJ_G_COUNT };
static const struct { int off, size; } tj_guard_fields[TJ_G_COUNT] = {
	[TJ_G_PS] = { TJ_S(product_shift), 1 }, [TJ_G_SAT] = { TJ_S(sat), 1 }, [TJ_G_SATA] = { TJ_S(sata), 1 },
	[TJ_G_MEN] = { TJ_S(modulo_enable), 1 }, [TJ_G_STEPI] = { TJ_S(stepi), 1 }, [TJ_G_STEPJ] = { TJ_S(stepj), 1 },
	[TJ_G_MODI] = { TJ_S(modi), 2 }, [TJ_G_MODJ] = { TJ_S(modj), 2 },
};
static uint32_t tj_guard_value(const teak_state_t *s, int g) {
	switch (g) {
		case TJ_G_PS: return s->product_shift;
		case TJ_G_SAT: return s->sat;
		case TJ_G_SATA: return s->sata;
		case TJ_G_MEN: return s->modulo_enable;
		case TJ_G_STEPI: return s->stepi;
		case TJ_G_STEPJ: return s->stepj;
		case TJ_G_MODI: return s->modi;
		default: return s->modj;
	}
}
/* checks all used guards against the translation-time state; mismatch -> branch to fail */
static void tj_emit_guards(const tj_ctx_t *c, const teak_state_t *s, const uint32_t *fail) {
	for (int g = 0; g < TJ_G_COUNT; g++) {
		if (!(c->guards & 1U << g))
			continue;
		uint32_t v = tj_guard_value(s, g);
		if (tj_guard_fields[g].size == 1)
			tj_ldrb(R0, RCORE, tj_guard_fields[g].off);
		else
			tj_ldrh(R0, RCORE, tj_guard_fields[g].off);
		if (tj_imm(v) >= 0) {
			tj_dpi(DP_CMP, 1, 0, R0, v);
		} else {
			tj_mov32(R1, v);
			tj_dpr(DP_CMP, 1, 0, R0, R1);
		}
		tj_b_c(C_NE, fail);
	}
}

/* instructions that may change a guarded mode field (conservative) */
static bool tj_may_write_mode(const teak_insn_t *in) {
	switch (in->opcode) {
		case TEAK_OP_LOAD_STEPI:
		case TEAK_OP_LOAD_STEPJ:
		case TEAK_OP_LOAD_MODI:
		case TEAK_OP_LOAD_MODJ:
		case TEAK_OP_BANK_EXCHANGE:
		case TEAK_OP_CONTEXT_STORE:
		case TEAK_OP_CONTEXT_RESTORE:
		case TEAK_OP_RETURN_INTERRUPT:
		case TEAK_OP_DELAYED_RETURN_INTERRUPT:
		case TEAK_OP_TRAP:
			return true;
		default: {
			uint8_t r = in->register_code, d = in->destination_register_code;
			return r == 8 || r == 9 || r == 10 || r == 14 || r == 15 || d == 8 || d == 9 || d == 10 || d == 14 ||
				d == 15;
		}
	}
}

static tj_ctx_t tj_c;	/* the translation in progress */

static inline uint32_t tj_packed(tj_ctx_t *c) {
	return (c->in->address & 0xFFFFU) | (c->i & 0xFFU) << 16 | (c->access & 0xFFU) << 24;
}

/* ---------------------------------------------------------------------------------------------- memory access */
/* rd = data[ra] (16 bit, zero-extended); rd != ra; clobbers r12 */
static void tj_dread(tj_ctx_t *c, int rd, int ra, teak_data_space_t space) {
	tj_slow_t *sl;

	if (c->nslow >= ARRAY_SIZE(c->slow)) {
		tjb.overflow = true;
		return;
	}
	if (c->flat) {	/* X RAM (Y space: Y RAM) straight from the flat base, the rest out of line */
		tj_rc_def(rd);
		tj_dpi(DP_CMP, 1, 0, ra, space == TEAK_DATA_SPACE_Y ? 0xEC00U : 0x8000U);
		sl = &c->slow[c->nslow++];
		sl->site = tj_b_stub(space == TEAK_DATA_SPACE_Y ? C_LO : C_HS);
		sl->kind = SLOW_READ_T;
		sl->ra = (uint8_t) ra;
		sl->rv = (uint8_t) rd;
		sl->space = (uint8_t) space;
		sl->packed = tj_packed(c);
		tj_dpr_c(C_AL, DP_MOV, 0, rd, 0, ra, SH_LSL, 1);
		tj_ldsthr(true, 0xB, rd, RFLAT, rd);
		sl->resume = tj_rc_resume();
		c->access++;
		tj_flat_reads++;
		return;
	}
	tj_dpr_c(C_AL, DP_MOV, 0, R12, 0, ra, SH_LSR, 8);
	if (space != TEAK_DATA_SPACE_ALL)
		tj_dpi(DP_ADD, 0, R12, R12, 256U * space);
	tj_ldr_rs(R12, RRD, R12, 2);	/* biased page (data_map.jit_read) */
	tj_rc_def(rd);	/* before the slow-path branch (register cache) */
	tj_dpi(DP_CMP, 1, 0, R12, 0);
	sl = &c->slow[c->nslow++];
	sl->site = tj_b_stub(C_EQ);
	sl->kind = SLOW_READ;
	sl->ra = (uint8_t) ra;
	sl->rv = (uint8_t) rd;
	sl->space = (uint8_t) space;
	sl->packed = tj_packed(c);
	tj_dpr_c(C_AL, DP_ADD, 0, R12, R12, ra, SH_LSL, 1);
	tj_ldrh(rd, R12, 0);
	sl->resume = tj_rc_resume();
	c->access++;
}

/* r2 = Y-space data[r0], r3 = XZ-space data[r1] (multiply dual): both page lookups first so their load latencies
 * overlap; Y is still accessed (and, through the slow path, synchronised) before X. */
static void tj_dread_yx(tj_ctx_t *c) {
	tj_slow_t *sy, *sx;

	if (c->nslow + 2 > ARRAY_SIZE(c->slow)) {
		tjb.overflow = true;
		return;
	}
	if (c->flat) {	/* Y from Y RAM, X from X RAM through the flat base; r2 / r3 are the scratch */
		tj_dread(c, R2, R0, TEAK_DATA_SPACE_Y);
		tj_dread(c, R3, R1, TEAK_DATA_SPACE_XZ);
		return;
	}
	/* el71-native: the page pointers in r2 / r3 themselves (r7, r12 keep cached values, e.g. the product) */
	tj_dpr_c(C_AL, DP_MOV, 0, R2, 0, R0, SH_LSR, 8);
	tj_dpr_c(C_AL, DP_MOV, 0, R3, 0, R1, SH_LSR, 8);
	tj_dpi(DP_ADD, 0, R2, R2, 256U * TEAK_DATA_SPACE_Y);
	tj_dpi(DP_ADD, 0, R3, R3, 256U * TEAK_DATA_SPACE_XZ);
	tj_ldr_rs(R2, RRD, R2, 2);
	tj_ldr_rs(R3, RRD, R3, 2);
	tj_dpi(DP_CMP, 1, 0, R2, 0);
	sy = &c->slow[c->nslow++];
	sy->site = tj_b_stub(C_EQ);
	sy->kind = SLOW_READ;
	sy->ra = R0;
	sy->rv = R2;
	sy->space = TEAK_DATA_SPACE_Y;
	sy->packed = tj_packed(c);
	tj_dpr_c(C_AL, DP_ADD, 0, R2, R2, R0, SH_LSL, 1);
	tj_ldrh(R2, R2, 0);
	sy->resume = tj_rc_resume();
	c->access++;
	tj_dpi(DP_CMP, 1, 0, R3, 0);
	sx = &c->slow[c->nslow++];
	sx->site = tj_b_stub(C_EQ);
	sx->kind = SLOW_READ;
	sx->ra = R1;
	sx->rv = R3;
	sx->space = TEAK_DATA_SPACE_XZ;
	sx->packed = tj_packed(c);
	tj_dpr_c(C_AL, DP_ADD, 0, R3, R3, R1, SH_LSL, 1);
	tj_ldrh(R3, R3, 0);
	sx->resume = tj_rc_resume();
	c->access++;
}

/* data[ra] = rv; clobbers r12 and rt (rt != ra, rv) */
static void tj_dwrite(tj_ctx_t *c, int ra, int rv, int rt) {
	tj_slow_t *sl;

	if (c->nslow >= ARRAY_SIZE(c->slow)) {
		tjb.overflow = true;
		return;
	}
	sl = &c->slow[c->nslow++];
	sl->kind = SLOW_WRITE;
	sl->ra = (uint8_t) ra;
	sl->rv = (uint8_t) rv;
	sl->packed = tj_packed(c);
	if (c->diff) {
		/* diff mode: every write goes through dwrite() so the data-write log sees it */
		sl->site = tj_b_stub(C_AL);
		sl->resume = tj_rc_resume();
		c->access++;
		return;
	}
	(void) rt;
	if (c->flat) {
		tj_rc_def(R12);
		tj_dpi(DP_CMP, 1, 0, ra, 0x8000U);
		sl->kind = SLOW_WRITE_T;
		sl->site = tj_b_stub(C_HS);
		tj_dpr_c(C_AL, DP_MOV, 0, R12, 0, ra, SH_LSL, 1);
		tj_ldsthr(false, 0xB, rv, RFLAT, R12);
		sl->resume = tj_rc_resume();
		c->access++;
		tj_flat_writes++;
		return;
	}
	tj_dpr_c(C_AL, DP_MOV, 0, R12, 0, ra, SH_LSR, 8);
	tj_wtab(R12, R12);
	tj_dpi(DP_CMP, 1, 0, R12, 0);
	sl->site = tj_b_stub(C_EQ);
	tj_dpr_c(C_AL, DP_ADD, 0, R12, R12, ra, SH_LSL, 1);
	tj_strh(rv, R12, 0);
	sl->resume = tj_rc_resume();
	c->access++;
}

/* slow-path stubs, emitted after the block body */
static int tj_stub_slot(int r) {
	if (r <= R3)
		return r;
	if (r == R12)
		return 4;
	if (r == RLR)
		return 5;
	return -1;
}
static void tj_stub_arg(int dst, int src) {
	int slot = tj_stub_slot(src);
	if (slot >= 0)
		tj_ldr(dst, RSP, slot * 4);
	else
		tj_mov(dst, src);
}
static void tj_emit_stubs(tj_ctx_t *c) {
	for (unsigned k = 0; k < c->nslow; k++) {
		tj_slow_t *sl = &c->slow[k];
		tj_patch(sl->site, tjb.p);
		if (sl->kind == SLOW_READ_T) {	/* page table (rv is the scratch: r12 may hold a cached value) */
			tj_dpr_c(C_AL, DP_MOV, 0, sl->rv, 0, sl->ra, SH_LSR, 8);
			if (sl->space != TEAK_DATA_SPACE_ALL)
				tj_dpi(DP_ADD, 0, sl->rv, sl->rv, 256U * sl->space);
			tj_ldr_rs(sl->rv, RRD, sl->rv, 2);
			tj_dpi(DP_CMP, 1, 0, sl->rv, 0);
			uint32_t *to_c = tj_b_raw(C_EQ, NULL);
			tj_dpr_c(C_AL, DP_ADD, 0, sl->rv, sl->rv, sl->ra, SH_LSL, 1);
			tj_ldrh(sl->rv, sl->rv, 0);
			tj_b_raw(C_AL, sl->resume);
			tj_patch(to_c, tjb.p);
		} else if (sl->kind == SLOW_WRITE_T) {	/* r12 is free here (defined by the inline path) */
			tj_dpr_c(C_AL, DP_MOV, 0, R12, 0, sl->ra, SH_LSR, 8);
			tj_wtab(R12, R12);
			tj_dpi(DP_CMP, 1, 0, R12, 0);
			uint32_t *to_c = tj_b_raw(C_EQ, NULL);
			tj_dpr_c(C_AL, DP_ADD, 0, R12, R12, sl->ra, SH_LSL, 1);
			tj_strh(sl->rv, R12, 0);
			tj_b_raw(C_AL, sl->resume);
			tj_patch(to_c, tjb.p);
		}
		tj_push(0x500F);	/* r0-r3, r12, lr */
		if (sl->kind == SLOW_READ || sl->kind == SLOW_READ_T) {
			tj_stub_arg(R1, sl->ra);
			tj_mov(R0, RCORE);
			tj_mov32(R2, sl->packed);
			tj_mov32(R3, sl->space);
			tj_call((const void *) tj_slow_read);
			int slot = tj_stub_slot(sl->rv);
			if (slot >= 0)
				tj_str(R0, RSP, slot * 4);
			else
				tj_mov(sl->rv, R0);
		} else {
			tj_stub_arg(R1, sl->ra);
			tj_stub_arg(R2, sl->rv);
			tj_mov(R0, RCORE);
			tj_mov32(R3, sl->packed);
			tj_call((const void *) tj_slow_write);
		}
		tj_pop(0x500F);
		tj_b_c(C_AL, sl->resume);
	}
}

/* ---------------------------------------------------------------------------------------------- operand helpers */
static int tj_r_off(uint8_t ar) {
	return TJ_S(r) + 2 * ar;
}

/* deferred post-modification (el71-native, register cache): a plain add of a translation-time constant is applied
 * by tj_rn_commit() in the address register itself once the access is done, so the stepped Rn stays in that host
 * register for the next instruction (no reload) */
static bool tj_rn_defer;	/* set by the caller around tj_rn_address: defer if possible */
static int32_t tj_rn_pending[4];	/* by rd (r0..r3): delta to commit, or 0 */
static uint8_t tj_rn_pending_ar[4];
static bool tj_rn_deferred[4];
static void tj_rn_commit(int rd) {
	if (rd > R3 || !tj_rn_deferred[rd])
		return;
	tj_rn_deferred[rd] = false;
	if (tj_rn_pending[rd] == 0)
		return;
	tj_addi(rd, rd, tj_rn_pending[rd]);
	tj_strh(rd, RCORE, tj_r_off(tj_rn_pending_ar[rd]));
}

/* rd = old Rn (zero-extended), Rn stepped (rn_address); clobbers r7, lr, r12 */
static void tj_rn_address(int rd, uint8_t ar, teak_step_t step, bool disable_modulo) {
	bool defer = tj_rn_defer && rd <= R3;
	tj_rn_defer = false;
	if (rd <= R3)
		tj_rn_deferred[rd] = false;
	tj_ldrh(rd, RCORE, tj_r_off(ar));
	if (step == TEAK_STEP_ZERO)
		return;
	if (tj_c.mode_known) {
		/* modulo / step fields guarded: constants */
		const teak_state_t *s0 = &tj_c.core->state;
		int32_t sv = 1;
		if (step == TEAK_STEP_DECREASE) {
			sv = -1;
		} else if (step == TEAK_STEP_PLUS_STEP) {
			tj_c.guards |= 1U << (ar < 4 ? TJ_G_STEPI : TJ_G_STEPJ);
			sv = sextract32(ar < 4 ? s0->stepi : s0->stepj, 0, 7);
		}
		if (!disable_modulo && ar < TEAK_MODULO_REGISTERS) {
			const teak_modulo_step_t *m = &s0->modulo_steps[ar][step - TEAK_STEP_INCREASE];
			tj_c.guards |= 1U << TJ_G_MEN;
			if (s0->modulo_enable & BIT(ar))
				tj_c.guards |= 1U << (ar < 4 ? TJ_G_MODI : TJ_G_MODJ);
			if (m->mask == 0)
				return;	/* modulo 0 or step 0: the register does not change */
			if (m->mask != 0xFFFFU) {
				int k = 32 - __builtin_clz(m->mask);	/* mask = 2^k - 1 */
				bool wraps = m->boundary <= m->mask;
				if (wraps && tj_imm(m->boundary) < 0)
					tj_mov32(R12, m->boundary);
				tj_ubfx(RLR, rd, 0, k);	/* low */
				if (wraps) {
					if (tj_imm(m->boundary) >= 0)
						tj_dpi(DP_CMP, 1, 0, RLR, m->boundary);
					else
						tj_dpr(DP_CMP, 1, 0, RLR, R12);
				}
				tj_addi(RLR, RLR, sv);
				tj_ubfx(RLR, RLR, 0, k);
				if (wraps)
					tj_mov32_c(C_EQ, RLR, m->wrap_target);
				tj_mov(R7, rd);
				tj_bfi(R7, RLR, 0, k);
				tj_strh(R7, RCORE, tj_r_off(ar));
				return;
			}
		}
		if (defer && sv >= -255 && sv <= 255) {
			tj_rn_deferred[rd] = true;
			tj_rn_pending[rd] = sv;
			tj_rn_pending_ar[rd] = ar;
			return;
		}
		tj_addi(RLR, rd, sv);
		tj_strh(RLR, RCORE, tj_r_off(ar));
		return;
	}
	if (!disable_modulo && ar < TEAK_MODULO_REGISTERS) {
		int m = TJ_S(modulo_steps) + (int) ((ar * TEAK_MODULO_STEP_MODES + (step - TEAK_STEP_INCREASE)) *
			sizeof(teak_modulo_step_t));
		tj_ldr(R7, RCORE, m + (int) offsetof(teak_modulo_step_t, mask));
		tj_dpr(DP_AND, 0, RLR, rd, R7);	/* low */
		tj_ldr(R12, RCORE, m + (int) offsetof(teak_modulo_step_t, boundary));
		tj_dpr(DP_CMP, 1, 0, RLR, R12);
		if (step == TEAK_STEP_INCREASE) {
			tj_dpi(DP_ADD, 0, RLR, RLR, 1);
		} else if (step == TEAK_STEP_DECREASE) {
			tj_dpi(DP_SUB, 0, RLR, RLR, 1);
		} else {
			tj_ldrb(R12, RCORE, ar < 4 ? TJ_S(stepi) : TJ_S(stepj));
			tj_sbfx(R12, R12, 0, 7);
			tj_dpr(DP_ADD, 0, RLR, RLR, R12);
		}
		tj_dpr(DP_AND, 0, RLR, RLR, R7);
		tj_ldst_c(C_EQ, true, false, RLR, RCORE, m + (int) offsetof(teak_modulo_step_t, wrap_target));
		tj_dpr(DP_BIC, 0, R7, rd, R7);
		tj_dpr(DP_ORR, 0, RLR, RLR, R7);
	} else {
		if (step == TEAK_STEP_INCREASE) {
			tj_dpi(DP_ADD, 0, RLR, rd, 1);
		} else if (step == TEAK_STEP_DECREASE) {
			tj_dpi(DP_SUB, 0, RLR, rd, 1);
		} else {
			tj_ldrb(R12, RCORE, ar < 4 ? TJ_S(stepi) : TJ_S(stepj));
			tj_sbfx(R12, R12, 0, 7);
			tj_dpr(DP_ADD, 0, RLR, rd, R12);
		}
	}
	tj_strh(RLR, RCORE, tj_r_off(ar));
}

/* flags64 of (lo, hi): fz fm fe fn as live; clobbers r7, lr */
static void tj_flags64(int lo, int hi, uint32_t live) {
	if (live & (FZ | FN)) {
		tj_dpr(DP_ORR, 1, R7, lo, hi);
		tj_dpi(DP_MOV, 0, R7, 0, 0);
		tj_dpi_c(C_EQ, DP_MOV, 0, R7, 0, 1);
		if (live & FZ)
			tj_strb(R7, RCORE, TJ_S(fz));
	}
	if (live & FM) {
		tj_ubfx(RLR, hi, 3, 1);
		tj_strb(RLR, RCORE, TJ_S(fm));
	}
	if (live & (FE | FN)) {
		tj_dpr_c(C_AL, DP_CMP, 1, 0, hi, lo, SH_ASR, 31);
		if (live & FN) {
			tj_dpr_c(C_AL, DP_EOR, 0, RLR, lo, lo, SH_LSL, 1);
			tj_dpr_c(C_AL, DP_MOV, 0, RLR, 0, RLR, SH_LSR, 31);
			tj_dpi_c(C_NE, DP_MOV, 0, RLR, 0, 0);
			tj_dpr(DP_ORR, 0, RLR, RLR, R7);
			tj_strb(RLR, RCORE, TJ_S(fn));
		}
		if (live & FE) {
			tj_dpi_c(C_NE, DP_MOV, 0, RLR, 0, 1);
			tj_dpi_c(C_EQ, DP_MOV, 0, RLR, 0, 0);
			tj_strb(RLR, RCORE, TJ_S(fe));
		}
	}
}

/* sticky flag |= bit in rv (0/1); clobbers r12 */
static void tj_sticky(int off, int rv) {
	tj_dpi(DP_CMP, 1, 0, rv, 0);
	tj_dpi_c(C_NE, DP_MOV, 0, R12, 0, 1);
	tj_ldst_c(C_NE, false, true, R12, RCORE, off);
}

/* saturate (lo, hi) to 32 bits unless the byte at flag_off (sat / sata) is set; flm |= saturated; clobbers r7 */
static void tj_saturate(int lo, int hi, int flag_off) {
	uint32_t *skip1 = NULL, *skip2;

	if (tj_c.mode_known && (flag_off == TJ_S(sat) || flag_off == TJ_S(sata))) {
		bool sat_flag = flag_off == TJ_S(sat);
		tj_c.guards |= 1U << (sat_flag ? TJ_G_SAT : TJ_G_SATA);
		if (sat_flag ? tj_c.core->state.sat : tj_c.core->state.sata)
			return;	/* saturation off for this translation */
	} else {
		tj_ldrb(R7, RCORE, flag_off);
		tj_dpi(DP_CMP, 1, 0, R7, 0);
		skip1 = tj_b_c(C_NE, NULL);
	}
	tj_dpr_c(C_AL, DP_CMP, 1, 0, hi, lo, SH_ASR, 31);
	if (skip1 == NULL) {	/* branch-free: overflow (NE) -> flm = 1, (lo, hi) = 0x7FFFFFFF ^ (hi >> 31) extended */
		tj_dpi_c(C_NE, DP_MOV, 0, R7, 0, 1);
		tj_ldst_c(C_NE, false, true, R7, RCORE, TJ_S(flm));
		tj_dpi_c(C_NE, DP_MVN, 0, R7, 0, 0x80000000U);
		tj_dpr_c(C_NE, DP_EOR, 0, lo, R7, hi, SH_ASR, 31);
		tj_dpr_c(C_NE, DP_MOV, 0, hi, 0, lo, SH_ASR, 31);
		return;
	}
	skip2 = tj_b_c(C_EQ, NULL);
	tj_dpi(DP_MOV, 0, R7, 0, 1);
	tj_strb(R7, RCORE, TJ_S(flm));
	tj_dpi(DP_CMP, 1, 0, hi, 0);
	tj_dpi_c(C_GE, DP_MVN, 0, lo, 0, 0x80000000U);
	tj_dpi_c(C_LT, DP_MOV, 0, lo, 0, 0x80000000U);
	tj_dpr_c(C_AL, DP_MOV, 0, hi, 0, lo, SH_ASR, 31);
	if (skip1 != NULL)
		tj_patch(skip1, tjb.p);
	tj_patch(skip2, tjb.p);
}

static int tj_acc_off(uint8_t ab_index) {	/* tcg_accumulator: 0,1 = b0,b1; 2,3 = a0,a1 */
	return ab_index < 2 ? TJ_S(b) + 8 * (ab_index & 1) : TJ_S(a) + 8 * (ab_index & 1);
}
static int tj_a_off(uint8_t index) {
	return TJ_S(a) + 8 * (index & 1);
}
static bool tj_is_half(uint8_t reg) {
	return (reg >= 16 && reg <= 19) || (reg >= 26 && reg <= 29);
}
static int tj_half_acc_off(uint8_t reg) {
	return reg < 20 ? TJ_S(b) + 8 * (reg & 1) : TJ_S(a) + 8 * (reg & 1);
}
static bool tj_half_high(uint8_t reg) {
	return reg < 18 || reg >= 28;
}

/* rd = 16-bit register (tcg_read_register when !mov, tcg_mov_read_register when mov); clobbers r7, r8, r9 */
static bool tj_read_reg(tj_ctx_t *c, int rd, uint8_t reg, bool mov) {
	if (reg < 6) {
		tj_ldrh(rd, RCORE, tj_r_off(reg));
	} else if (reg == 6) {
		tj_ldrh(rd, RCORE, tj_r_off(7));
	} else if (reg == 7) {
		tj_ldrh(rd, RCORE, TJ_S(y));
	} else if (reg == 12) {
		tj_mov32(rd, insn_end(c->in));
	} else if (reg == 13) {
		tj_ldrh(rd, RCORE, TJ_S(sp));
	} else if (reg == 31) {
		tj_ldrh(rd, RCORE, TJ_S(shift_value));
	} else if (reg == 14 || reg == 15) {	/* cfgi / cfgj: step | mod << 7 */
		tj_ldrh(rd, RCORE, reg == 14 ? TJ_S(modi) : TJ_S(modj));
		tj_ldrb(R12, RCORE, reg == 14 ? TJ_S(stepi) : TJ_S(stepj));
		tj_dpr_c(C_AL, DP_ORR, 0, rd, R12, rd, SH_LSL, 7);
		tj_uxth(rd, rd);
	} else if (reg == 24 || reg == 25) {
		tj_ldrh(rd, RCORE, tj_a_off(reg));
	} else if (tj_is_half(reg)) {
		int off = tj_half_acc_off(reg);
		if (!mov) {
			if (tj_half_high(reg))
				tj_ldrh(rd, RCORE, off + 2);
			else
				tj_ldrh(rd, RCORE, off);
			return true;
		}
		if (tj_c.mode_known && tj_c.core->state.sat) {	/* saturation off (guarded): the half itself */
			tj_c.guards |= 1U << TJ_G_SAT;
			tj_ldrh(rd, RCORE, tj_half_high(reg) ? off + 2 : off);
			return true;
		}
		tj_ldrd(R8, RCORE, off);
		tj_saturate(R8, R9, TJ_S(sat));
		if (tj_half_high(reg))
			tj_ubfx(rd, R8, 16, 16);
		else
			tj_uxth(rd, R8);
	} else {
		return false;
	}
	return true;
}

/* store a 16-bit value (zero-extended in rv) to a register with tcg_mov_write_register semantics (= the
 * tcg_write_register semantics for the non-accumulator codes handled here); clobbers r7, r8, r9, lr */
static bool tj_write_reg(tj_ctx_t *c, uint8_t reg, int rv, uint32_t live) {
	if (reg < 6) {
		tj_strh(rv, RCORE, tj_r_off(reg));
	} else if (reg == 6) {
		tj_strh(rv, RCORE, tj_r_off(7));
	} else if (reg == 7) {
		tj_strh(rv, RCORE, TJ_S(y));
	} else if (reg == 13) {
		tj_strh(rv, RCORE, TJ_S(sp));
	} else if (reg == 31) {
		tj_strh(rv, RCORE, TJ_S(shift_value));
	} else if (reg == 24 || reg == 25 || tj_is_half(reg)) {
		int off = reg >= 24 && reg <= 25 ? tj_a_off(reg) : tj_half_acc_off(reg);
		if (reg == 24 || reg == 25) {
			tj_sxth(R8, rv);
		} else if (tj_half_high(reg)) {
			tj_dpr_c(C_AL, DP_MOV, 0, R8, 0, rv, SH_LSL, 16);
		} else {
			tj_mov(R8, rv);
		}
		tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
		if (!(reg == 24 || reg == 25 || tj_half_high(reg)))
			tj_dpi(DP_MOV, 0, R9, 0, 0);
		tj_flags64(R8, R9, live);
		tj_strd(R8, RCORE, off);
	} else {
		return false;
	}
	return true;
}

/* product forwarding: a multiply whose next instruction accumulates the shifted product leaves that in r8/r9
 * (tj_pf_avail, cleared by any write to r8/r9, label or call: teak_jit_emit.h) */
static int tj_pf_ps;
static bool tj_pf_on = true;	/* EL71_DSP_JIT_PF=0: off (A/B tests) */
static uint64_t tj_pf_hits, tj_pf_made;
/* an instruction that neither writes p / pe / the product shift nor ends the straight line: a forwarded product
 * survives it (r8/r9 are still checked by the emitter: any write to them ends the forwarding) */
static bool tj_safe_dst(uint8_t r) {
	return r <= 7 || r == 13 || (r >= 16 && r <= 19) || (r >= 24 && r <= 29) || r == 31;
}
static bool tj_insn_keeps_product(const teak_insn_t *in) {
	switch (in->opcode) {
		case TEAK_OP_NOP:
		case TEAK_OP_MODIFY_RN:
		case TEAK_OP_MODA4_ACCUMULATOR:
		case TEAK_OP_MODB3_ACCUMULATOR:
		case TEAK_OP_MOV_REGISTER_DATA_RN_STEP:
		case TEAK_OP_MOV_REGISTER_DATA_IMM8:
			return true;
		case TEAK_OP_ALU_IMMEDIATE_ACCUMULATOR:
		case TEAK_OP_ALU_DATA_IMM8_ACCUMULATOR:
		case TEAK_OP_ALU_DATA_IMM16_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET16_ACCUMULATOR:
		case TEAK_OP_ALU_RN_STEP_ACCUMULATOR:
		case TEAK_OP_ALU_REGISTER_ACCUMULATOR:
			return !tcg_alu_uses_multiply(in->alu_operation);
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
		case TEAK_OP_MOV_DATA_IMM8_REGISTER:
			return tj_safe_dst(in->register_code);
		case TEAK_OP_MOV_REGISTER_REGISTER:
			return tj_safe_dst(in->destination_register_code);
		default:
			return false;
	}
}

static bool tj_next_uses_product(const tj_ctx_t *c) {
	if (c->blk == NULL)
		return false;
	uint32_t j = c->i + 1;
	while (j < c->n && j < c->i + 8 && tj_insn_keeps_product(c->blk->instructions[j]))
		j++;
	if (j >= c->n)
		return false;
	const teak_insn_t *nx = c->blk->instructions[j];
	switch (nx->opcode) {
		case TEAK_OP_MULTIPLY_DUAL_RN:
		case TEAK_OP_MULTIPLY_RN_STEP:
		case TEAK_OP_MULTIPLY_IMMEDIATE:
		case TEAK_OP_MULTIPLY_DATA_IMM8:
		case TEAK_OP_MULTIPLY_RN_IMMEDIATE:
			break;
		case TEAK_OP_MULTIPLY_REGISTER:
			if (nx->register_code == 24 || nx->register_code == 25)
				return false;
			break;
		default:
			return false;
	}
	switch (nx->multiply_operation) {
		case TEAK_MULTIPLY_MAC: case TEAK_MULTIPLY_MACUS: case TEAK_MULTIPLY_MACSU: case TEAK_MULTIPLY_MAA:
		case TEAK_MULTIPLY_MACUU: case TEAK_MULTIPLY_MAASU: case TEAK_MULTIPLY_MSU:
			return true;
		default:
			return false;
	}
}

/* (lo, hi) = shifted_product(); needs a known product shift */
static bool tj_shifted_product(tj_ctx_t *c, int lo, int hi) {
	if (c->ps < 0)
		return false;
	if (c->ps_entry) {
		c->ps_entry_used = true;
		c->guards |= 1U << TJ_G_PS;
	}
	if (tj_pf_use && lo == R8 && hi == R9 && tj_pf_ps == c->ps && tj_pf_on) {
		tj_pf_hits++;
		return true;	/* the previous instruction's multiply left it in r8/r9 */
	}
	tj_ldr(lo, RCORE, TJ_S(p));
	tj_ldrb(hi, RCORE, TJ_S(product_extension));
	tj_dpi(DP_RSB, 0, hi, hi, 0);
	switch (c->ps) {
		case 1:
			tj_dpr_c(C_AL, DP_MOV, 0, lo, 0, lo, SH_LSR, 1);
			tj_dpr_c(C_AL, DP_ORR, 0, lo, lo, hi, SH_LSL, 31);
			tj_dpr_c(C_AL, DP_MOV, 0, hi, 0, hi, SH_ASR, 1);
			break;
		case 2:
		case 3: {
			int k = c->ps - 1;
			tj_dpr_c(C_AL, DP_MOV, 0, hi, 0, hi, SH_LSL, k);
			tj_dpr_c(C_AL, DP_ORR, 0, hi, hi, lo, SH_LSR, 32 - k);
			tj_dpr_c(C_AL, DP_MOV, 0, lo, 0, lo, SH_LSL, k);
			break;
		}
		default:
			break;
	}
	return true;
}

/* (r10, r11) +-= (r8, r9), both sign-extended 36-bit (the accumulator is made so first): the result is sx36'd,
 * fv (if live) / fvl from "the exact sum does not fit in 36 bits"; clobbers r7, r12 */
static void tj_ovf_add(bool sub, uint32_t live) {
	tj_sbfx(R11, R11, 0, 4);
	tj_dpr(sub ? DP_SUB : DP_ADD, 1, R10, R10, R8);
	tj_dpr(sub ? DP_SBC : DP_ADC, 0, R11, R11, R9);
	tj_sbfx(R7, R11, 0, 4);
	tj_dpr(DP_CMP, 1, 0, R7, R11);
	tj_mov(R11, R7);
	tj_dpi_c(C_NE, DP_MOV, 0, R12, 0, 1);
	if (live & FV) {
		tj_dpi_c(C_EQ, DP_MOV, 0, R12, 0, 0);
		tj_strb(R12, RCORE, TJ_S(fv));
	}
	tj_ldst_c(C_NE, false, true, R12, RCORE, TJ_S(fvl));
}

/* el71-native round 8 (EL71_DSP_JIT_OVF): set by callers whose operand (r8, r9) is a sign-extended 36-bit value
 * (products, 16-bit operands): add / sub then get the 36-bit overflow from the exact 64-bit sum (result does not
 * fit in 36 bits) instead of the xor / bic form; consumed by tj_alu_acc */
static bool tj_opnd_canon;
static bool tj_ovf_on = true;
/* alu_accumulator(index, op, operand in (r8, r9)): result in (r10, r11); clobbers r7, lr, r12 */
static bool tj_alu_acc(tj_ctx_t *c, uint8_t index, teak_alu_operation_t op, uint32_t live) {
	bool comparison = false, saturating = false;
	bool canon = tj_opnd_canon && tj_ovf_on && !(live & FC), done_sx = false;
	tj_opnd_canon = false;

	bool add_sub = op == TEAK_ALU_ADD || op == TEAK_ALU_ADDH || op == TEAK_ALU_ADDL || op == TEAK_ALU_SUB ||
		op == TEAK_ALU_SUBH || op == TEAK_ALU_SUBL || op == TEAK_ALU_CMP || op == TEAK_ALU_CMPU;
	tj_ldrd(R10, RCORE, tj_a_off(index));
	switch (op) {	/* written back below on every path (tj_saturate's branches are internal): drop the old value */
		case TEAK_ALU_OR: case TEAK_ALU_AND: case TEAK_ALU_XOR: case TEAK_ALU_ADD: case TEAK_ALU_ADDH:
		case TEAK_ALU_ADDL: case TEAK_ALU_SUB: case TEAK_ALU_SUBH: case TEAK_ALU_SUBL:
			tj_rc_forget(tj_a_off(index), 8);
			break;
		default:
			break;
	}
	/* the 36-bit masking matters only for the carry out of bit 35 (fc0) and for the logic ops' upper bits; the
	 * overflow bit (35) and the sign-extended result do not depend on bits >= 36 of the inputs */
	if (add_sub && (live & FC)) {
		tj_dpi(DP_AND, 0, R11, R11, 0xF);
		tj_dpi(DP_AND, 0, R9, R9, 0xF);
	}
	switch (op) {
		case TEAK_ALU_OR:
			tj_dpr(DP_ORR, 0, R10, R10, R8);
			tj_dpr(DP_ORR, 0, R11, R11, R9);
			break;
		case TEAK_ALU_AND:
			tj_dpr(DP_AND, 0, R10, R10, R8);
			tj_dpr(DP_AND, 0, R11, R11, R9);
			break;
		case TEAK_ALU_XOR:
			tj_dpr(DP_EOR, 0, R10, R10, R8);
			tj_dpr(DP_EOR, 0, R11, R11, R9);
			break;
		case TEAK_ALU_ADD:
		case TEAK_ALU_ADDH:
		case TEAK_ALU_ADDL:
			saturating = true;
			if (canon) {
				tj_ovf_add(false, live);
				done_sx = true;
				break;
			}
			tj_mov(RLR, R11);
			tj_dpr(DP_ADD, 1, R10, R10, R8);
			tj_dpr(DP_ADC, 0, R11, R11, R9);
			if (live & FC) {
				tj_ubfx(R7, R11, 4, 1);
				tj_strb(R7, RCORE, TJ_S(fc0));
			}
			tj_dpr(DP_EOR, 0, R7, RLR, R11);
			tj_dpr(DP_EOR, 0, RLR, RLR, R9);
			tj_dpr(DP_BIC, 0, R7, R7, RLR);
			tj_ubfx(R7, R7, 3, 1);
			if (live & FV)
				tj_strb(R7, RCORE, TJ_S(fv));
			tj_sticky(TJ_S(fvl), R7);
			break;
		case TEAK_ALU_CMP:
		case TEAK_ALU_CMPU:
			comparison = true;
			QEMU_FALLTHROUGH;
		case TEAK_ALU_SUB:
		case TEAK_ALU_SUBH:
		case TEAK_ALU_SUBL:
			saturating = !comparison;
			if (canon) {
				tj_ovf_add(true, live);
				done_sx = true;
				break;
			}
			tj_mov(RLR, R11);
			tj_dpr(DP_SUB, 1, R10, R10, R8);
			tj_dpr(DP_SBC, 0, R11, R11, R9);
			if (live & FC) {
				tj_ubfx(R7, R11, 4, 1);
				tj_strb(R7, RCORE, TJ_S(fc0));
			}
			tj_dpr(DP_EOR, 0, R7, RLR, R11);
			tj_dpr(DP_EOR, 0, RLR, RLR, R9);
			tj_dpr(DP_AND, 0, R7, R7, RLR);
			tj_ubfx(R7, R7, 3, 1);
			if (live & FV)
				tj_strb(R7, RCORE, TJ_S(fv));
			tj_sticky(TJ_S(fvl), R7);
			break;
		default:
			return false;
	}
	if (!done_sx)
		tj_sbfx(R11, R11, 0, 4);
	tj_flags64(R10, R11, live);
	if (comparison)
		return true;
	if (saturating)
		tj_saturate(R10, R11, TJ_S(sata));
	tj_strd(R10, RCORE, tj_a_off(index));
	return true;
}

static uint32_t tj_alu_writes(teak_alu_operation_t op) {
	switch (op) {
		case TEAK_ALU_OR:
		case TEAK_ALU_AND:
		case TEAK_ALU_XOR:
			return FZ | FM | FN | FE;
		case TEAK_ALU_TST0:
		case TEAK_ALU_TST1:
			return FZ;
		case TEAK_ALU_MSU:
		case TEAK_ALU_SQR:
		case TEAK_ALU_SQRA:
			return 0;
		default:
			return FALL;
	}
}


/* shift_left / shift_right / shift_zero (n > 0 left, n < 0 right, |n| <= 31) of the masked value in (r10, r11);
 * result (not yet sx36) in (r10, r11); fc0 (if live), fv / fvl as the interpreter (depend on s); clobbers r7, r8,
 * r9, lr, r12 */
static void tj_shift_value(int n, uint32_t live) {
	uint32_t *skip;

	if (n == 0) {
		tj_dpi(DP_MOV, 0, R7, 0, 0);
		if (live & FC)
			tj_strb(R7, RCORE, TJ_S(fc0));
		tj_ldrb(R12, RCORE, TJ_S(s));
		tj_dpi(DP_CMP, 1, 0, R12, 0);
		tj_ldst_c(C_EQ, false, true, R7, RCORE, TJ_S(fv));
		return;
	}
	if (n > 0) {
		/* fc0 = bit 36 - n of value */
		if (n <= 4)
			tj_ubfx(R7, R11, 4 - n, 1);
		else
			tj_ubfx(R7, R10, 36 - n, 1);
		if (live & FC)
			tj_strb(R7, RCORE, TJ_S(fc0));
		/* overflow: bits 35-n..35 not all equal; r8 = hi_s */
		tj_sbfx(R8, R11, 0, 4);
		if (n <= 3) {
			tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, n == 3 ? SH_LSL : SH_ASR, 3 - n);	/* ASR #0 would be #32 */
		} else {
			int k = 35 - n;
			tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R10, SH_LSR, k);
			tj_dpr_c(C_AL, DP_ORR, 0, R9, R9, R8, SH_LSL, 32 - k);
		}
		tj_dpr_c(C_AL, DP_CMP, 1, 0, R9, R8, SH_ASR, 31);
		tj_dpi(DP_MOV, 0, R9, 0, 0);
		tj_dpi_c(C_NE, DP_MOV, 0, R9, 0, 1);
		tj_ldrb(R12, RCORE, TJ_S(s));
		tj_dpi(DP_CMP, 1, 0, R12, 0);
		skip = tj_b_c(C_NE, NULL);
		tj_strb(R9, RCORE, TJ_S(fv));
		tj_sticky(TJ_S(fvl), R9);
		tj_patch(skip, tjb.p);
		/* result */
		tj_dpr_c(C_AL, DP_MOV, 0, R11, 0, R11, SH_LSL, n);
		tj_dpr_c(C_AL, DP_ORR, 0, R11, R11, R10, SH_LSR, 32 - n);
		tj_dpr_c(C_AL, DP_MOV, 0, R10, 0, R10, SH_LSL, n);
		return;
	}
	n = -n;
	/* fc0 = bit n-1 of value */
	tj_ubfx(R7, R10, n - 1, 1);
	if (live & FC)
		tj_strb(R7, RCORE, TJ_S(fc0));
	tj_ldrb(R12, RCORE, TJ_S(s));
	tj_dpi(DP_CMP, 1, 0, R12, 0);
	tj_dpi_c(C_EQ, DP_MOV, 0, R7, 0, 0);
	tj_ldst_c(C_EQ, false, true, R7, RCORE, TJ_S(fv));
	skip = tj_b_c(C_NE, NULL);
	tj_sbfx(R11, R11, 0, 4);	/* s == 0: arithmetic */
	tj_patch(skip, tjb.p);
	tj_dpr_c(C_AL, DP_MOV, 0, R10, 0, R10, SH_LSR, n);
	tj_dpr_c(C_AL, DP_ORR, 0, R10, R10, R11, SH_LSL, 32 - n);
	tj_dpr_c(C_AL, DP_MOV, 0, R11, 0, R11, SH_ASR, n);	/* logical case: hi < 16, asr == lsr */
}

/* (r8, r9) = 16-bit operand in rv extended as alu_value16 does for op */
static void tj_alu_operand16(int rv, teak_alu_operation_t op) {
	if (alu_sign_extends_16(op)) {
		tj_sxth(R8, rv);
		tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
	} else {
		tj_uxth(R8, rv);
		tj_dpi(DP_MOV, 0, R9, 0, 0);
	}
	if (alu_shifts_operand(op)) {
		tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 16);
		tj_dpr_c(C_AL, DP_MOV, 0, R8, 0, R8, SH_LSL, 16);
	}
}

/* accumulator_test(index, ones, operand in rv) */
static void tj_acc_test(uint8_t index, bool ones, int rv) {
	tj_ldrh(R7, RCORE, tj_a_off(index));
	tj_dpr(DP_AND, 0, RLR, rv, R7);
	tj_uxth(RLR, RLR);
	if (ones)
		tj_dpr(DP_CMP, 1, 0, RLR, R7);
	else
		tj_dpi(DP_CMP, 1, 0, RLR, 0);
	tj_dpi(DP_MOV, 0, R7, 0, 0);
	tj_dpi_c(C_EQ, DP_MOV, 0, R7, 0, 1);
	tj_strb(R7, RCORE, TJ_S(fz));
}

static bool tj_alu_multiply(tj_ctx_t *c, const teak_insn_t *in, int rv, uint32_t live);
/* alu_value16(op, operand rv) */
static bool tj_alu_value16(tj_ctx_t *c, const teak_insn_t *in, int rv, uint32_t live) {
	teak_alu_operation_t op = in->alu_operation;
	if (op == TEAK_ALU_TST0 || op == TEAK_ALU_TST1) {
		tj_acc_test(in->accumulator_index, op == TEAK_ALU_TST1, rv);
		return true;
	}
	if (tcg_alu_uses_multiply(op))
		return tj_alu_multiply(c, in, rv, live);
	tj_alu_operand16(rv, op);
	tj_opnd_canon = true;
	return tj_alu_acc(c, in->accumulator_index, op, live);
}

/* multiply(x in rx (zero-extended), ux, uy) with y = state y0; clobbers r7, lr, r12 */
static int tj_y_reg = -1;	/* register holding y0 (zero-extended) for the next tj_multiply, -1: load it */
static void tj_multiply(int rx, bool ux, bool uy) {
	tj_strh(rx, RCORE, TJ_S(x));
	if (tj_y_reg >= 0)
		tj_mov(RLR, tj_y_reg);
	else
		tj_ldrh(RLR, RCORE, TJ_S(y));
	tj_y_reg = -1;
	if (!ux && !uy) {
		tj_smulbb(R7, rx, RLR);
	} else if (ux && !uy) {
		tj_sxth(RLR, RLR);
		tj_mul(R7, rx, RLR);
	} else if (!ux && uy) {
		tj_sxth(R12, rx);
		tj_mul(R7, R12, RLR);
	} else {
		tj_mul(R7, rx, RLR);
	}
	tj_str(R7, RCORE, TJ_S(p));
	if (ux && uy)
		tj_dpi(DP_MOV, 0, RLR, 0, 0);
	else
		tj_dpr_c(C_AL, DP_MOV, 0, RLR, 0, R7, SH_LSR, 31);
	tj_strb(RLR, RCORE, TJ_S(product_extension));	/* r7 keeps p (register cache) */
	if (tj_pf_on && tj_c.ps >= 0 && tj_next_uses_product(&tj_c)) {
		/* shifted_product() of (p = r7, pe = ux && uy ? 0 : p >> 31) for the next instruction */
		bool u = ux && uy;
		int sh = u ? SH_LSR : SH_ASR;
		switch (tj_c.ps) {
			case 0:
				tj_mov(R8, R7);
				if (u)
					tj_dpi(DP_MOV, 0, R9, 0, 0);
				else
					tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R7, SH_ASR, 31);
				break;
			case 1:
				tj_dpr_c(C_AL, DP_MOV, 0, R8, 0, R7, sh, 1);
				if (u)
					tj_dpi(DP_MOV, 0, R9, 0, 0);
				else
					tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R7, SH_ASR, 31);
				break;
			default: {
				int k = tj_c.ps - 1;
				tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R7, sh, 32 - k);
				tj_dpr_c(C_AL, DP_MOV, 0, R8, 0, R7, SH_LSL, k);
				break;
			}
		}
		tj_pf_ps = tj_c.ps;
		tj_pf_avail = true;
		tj_pf_made++;
	}
}

/* multiply_operation(op, x in rx); rx must not be r7-r12/lr */
/* tj_multiply_operation() will succeed for this instruction (no fallback after code was emitted) */
static bool tj_mul_native(const tj_ctx_t *c, const teak_insn_t *in) {
	switch (in->multiply_operation) {
		case TEAK_MULTIPLY_MPY: case TEAK_MULTIPLY_MPYSU:
			return true;
		case TEAK_MULTIPLY_MAC: case TEAK_MULTIPLY_MACUS: case TEAK_MULTIPLY_MACSU: case TEAK_MULTIPLY_MAA:
		case TEAK_MULTIPLY_MACUU: case TEAK_MULTIPLY_MAASU: case TEAK_MULTIPLY_MSU:
			return c->ps >= 0;
		default:
			return false;
	}
}

static bool tj_multiply_operation(tj_ctx_t *c, const teak_insn_t *in, teak_multiply_operation_t op, int rx,
	uint32_t live
) {
	bool ux = false, uy = false, add = false, sub = false, aligned = false;

	switch (op) {
		case TEAK_MULTIPLY_MPY: break;
		case TEAK_MULTIPLY_MPYSU: ux = true; break;
		case TEAK_MULTIPLY_MAC: add = true; break;
		case TEAK_MULTIPLY_MACUS: add = true; uy = true; break;
		case TEAK_MULTIPLY_MACSU: add = true; ux = true; break;
		case TEAK_MULTIPLY_MAA: add = true; aligned = true; break;
		case TEAK_MULTIPLY_MACUU: add = true; ux = true; uy = true; break;
		case TEAK_MULTIPLY_MAASU: add = true; aligned = true; ux = true; break;
		case TEAK_MULTIPLY_MSU: sub = true; break;
		default: return false;
	}
	if (add || sub) {
		bool register_operand = in->opcode == TEAK_OP_MULTIPLY_REGISTER ||
			in->opcode == TEAK_OP_ALU_REGISTER_ACCUMULATOR;
		if (register_operand && (in->register_code == 24 || in->register_code == 25)) {
			tj_ldrd(R8, RCORE, tj_a_off(in->register_code));
		} else {
			if (!tj_shifted_product(c, R8, R9))
				return false;
			if (aligned) {
				tj_dpr_c(C_AL, DP_MOV, 0, R8, 0, R8, SH_LSR, 16);
				tj_dpr_c(C_AL, DP_ORR, 0, R8, R8, R9, SH_LSL, 16);
				tj_sbfx(R8, R8, 0, 24);
				tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
			}
		}
		tj_rc_forget(TJ_S(p), 4);	/* old product consumed: tj_multiply stores the new p / pe */
		tj_rc_forget(TJ_S(product_extension), 1);
		tj_opnd_canon = !(register_operand && (in->register_code == 24 || in->register_code == 25));
		if (!tj_alu_acc(c, in->accumulator_index, add ? TEAK_ALU_ADD : TEAK_ALU_SUB, live))
			return false;
	} else {
		tj_rc_forget(TJ_S(p), 4);
		tj_rc_forget(TJ_S(product_extension), 1);
	}
	tj_multiply(rx, ux, uy);
	return true;
}

/* alu_multiply_operation: msu (y kept) / sqr (y = x, mpy) / sqra (y = x, mac) with x = operand in rv */
static bool tj_alu_multiply(tj_ctx_t *c, const teak_insn_t *in, int rv, uint32_t live) {
	teak_multiply_operation_t op;
	switch (in->alu_operation) {
		case TEAK_ALU_MSU: op = TEAK_MULTIPLY_MSU; break;
		case TEAK_ALU_SQR: op = TEAK_MULTIPLY_MPY; break;
		case TEAK_ALU_SQRA: op = TEAK_MULTIPLY_MAC; break;
		default: return false;
	}
	tj_uxth(R3, rv);
	if (in->alu_operation != TEAK_ALU_MSU) {
		tj_strh(R3, RCORE, TJ_S(y));
		tj_y_reg = R3;
	}
	return tj_multiply_operation(c, in, op, R3, live);
}

static uint32_t tj_multiply_writes(teak_multiply_operation_t op) {
	return op == TEAK_MULTIPLY_MPY || op == TEAK_MULTIPLY_MPYSU ? 0 : FALL;
}

/* condition: emits the test, returns the ARM condition that holds when the Teak condition is true; clobbers r7, lr */
static int tj_cond(teak_condition_t cond) {
	switch (cond) {
		case TEAK_COND_TRUE:
			return C_AL;
		case TEAK_COND_EQ:
		case TEAK_COND_NEQ:
			tj_ldrb(R7, RCORE, TJ_S(fz));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return cond == TEAK_COND_EQ ? C_NE : C_EQ;
		case TEAK_COND_GT:
		case TEAK_COND_LE:
			tj_ldrb(R7, RCORE, TJ_S(fz));
			tj_ldrb(RLR, RCORE, TJ_S(fm));
			tj_dpr(DP_ORR, 1, R7, R7, RLR);
			return cond == TEAK_COND_GT ? C_EQ : C_NE;
		case TEAK_COND_GE:
		case TEAK_COND_LT:
			tj_ldrb(R7, RCORE, TJ_S(fm));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return cond == TEAK_COND_GE ? C_EQ : C_NE;
		case TEAK_COND_NN:
			tj_ldrb(R7, RCORE, TJ_S(fn));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return C_EQ;
		case TEAK_COND_C:
			tj_ldrb(R7, RCORE, TJ_S(fc0));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return C_NE;
		case TEAK_COND_V:
			tj_ldrb(R7, RCORE, TJ_S(fv));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return C_NE;
		case TEAK_COND_E:
			tj_ldrb(R7, RCORE, TJ_S(fe));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return C_NE;
		case TEAK_COND_L:
			tj_ldrb(R7, RCORE, TJ_S(flm));
			tj_ldrb(RLR, RCORE, TJ_S(fvl));
			tj_dpr(DP_ORR, 1, R7, R7, RLR);
			return C_NE;
		case TEAK_COND_NR:
			tj_ldrb(R7, RCORE, TJ_S(fr));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return C_EQ;
		case TEAK_COND_NIU0:
		case TEAK_COND_IU0:
			tj_ldrb(R7, RCORE, TJ_S(iu));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return cond == TEAK_COND_NIU0 ? C_EQ : C_NE;
		case TEAK_COND_IU1:
			tj_ldrb(R7, RCORE, TJ_S(iu) + 1);
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			return C_NE;
		default:
			return -1;
	}
}

static uint32_t tj_cond_reads(teak_condition_t cond) {
	switch (cond) {
		case TEAK_COND_TRUE: return 0;
		case TEAK_COND_EQ: case TEAK_COND_NEQ: return FZ;
		case TEAK_COND_GT: case TEAK_COND_LE: return FZ | FM;
		case TEAK_COND_GE: case TEAK_COND_LT: return FM;
		case TEAK_COND_NN: return FN;
		case TEAK_COND_C: return FC;
		case TEAK_COND_V: return FV;
		case TEAK_COND_E: return FE;
		default: return 0;	/* flm, fvl, fr, iu: always stored */
	}
}

static int tj_inv(int cc) {
	return cc ^ 1;
}

/* s->pc = v; exit_reason = reason (conditional; reason < 0: exit_reason unchanged) */
static void tj_set_pc_c(int cc, uint32_t pc, int reason) {
	tj_mov32_c(cc, R12, pc);
	tj_ldst_c(cc, false, false, R12, RCORE, TJ_S(pc));
	if (reason < 0)
		return;
	tj_mov32_c(cc, R12, (uint32_t) reason);
	tj_ldst_c(cc, false, false, R12, RCORE, TJ_S(exit_reason));
}

/* push_pc(return_address) — r0..r3 free */
static void tj_push_pc(tj_ctx_t *c, uint32_t ret) {
	uint32_t *skip;

	tj_ldrh(R0, RCORE, TJ_S(sp));
	tj_dpi(DP_SUB, 0, R0, R0, 1);
	tj_uxth(R0, R0);
	tj_mov32(R1, ret & 0xFFFFU);
	tj_dwrite(c, R0, R1, R2);
	tj_ldrb(R7, RCORE, TJ_S(cpc));
	tj_dpi(DP_CMP, 1, 0, R7, 0);
	skip = tj_b_c(C_NE, NULL);
	tj_dpi(DP_SUB, 0, R0, R0, 1);
	tj_uxth(R0, R0);
	tj_mov32(R1, ret >> 16);
	tj_dwrite(c, R0, R1, R2);
	tj_patch(skip, tjb.p);
	tj_strh(R0, RCORE, TJ_S(sp));
}


/* ALB on memory (alb_memory): the whole instruction in C when a page is not mapped (its slow path differs from
 * dread/dwrite: no wait states, one access number) */
static void tj_alb_mem(teak_tcg_core_t *core, uint32_t address, uint32_t packed, uint32_t mask_op) {
	ix_t x = { .core = core, .s = &core->state, .pc = packed & 0xFFFFU, .cycle = packed >> 16 & 0xFFU,
		.access = packed >> 24 };
	alb_memory(&x, address, (uint16_t) mask_op, (teak_alb_operation_t) (mask_op >> 16));
	core->jit_wexit = qatomic_read(&core->state.exit_request) | qatomic_read(&core->state.interrupt_request);
}

/* r1 = tcg_alb_result(op, value r1, mask): fz/fm/fc0 as the interpreter; for TST only fz (r1 unchanged) */
static void tj_alb_result(teak_alb_operation_t op, uint16_t mask, uint32_t live, bool inline_register) {
	tj_mov32(R7, mask);
	switch (op) {
		case TEAK_ALB_SET: tj_dpr(DP_ORR, 0, R1, R1, R7); break;
		case TEAK_ALB_RST: tj_dpr(DP_BIC, 0, R1, R1, R7); break;
		case TEAK_ALB_CHNG: tj_dpr(DP_EOR, 0, R1, R1, R7); break;
		case TEAK_ALB_ADDV:
			tj_dpr(DP_ADD, 0, R1, R1, R7);
			if (live & FC) {
				tj_dpr_c(C_AL, DP_MOV, 0, RLR, 0, R1, SH_LSR, 16);
				tj_strb(RLR, RCORE, TJ_S(fc0));
			}
			tj_uxth(R1, R1);
			break;
		case TEAK_ALB_CMPV:
		case TEAK_ALB_SUBV:
			tj_dpr(DP_SUB, 1, R1, R1, R7);	/* borrow: C clear */
			if (live & FC) {
				tj_dpi(DP_MOV, 0, RLR, 0, 0);
				tj_dpi_c(C_LO, DP_MOV, 0, RLR, 0, 1);
				tj_strb(RLR, RCORE, TJ_S(fc0));
			}
			tj_uxth(R1, R1);
			break;
		case TEAK_ALB_TST0:
		case TEAK_ALB_TST1:
			tj_dpr(DP_AND, 0, RLR, R1, R7);
			tj_dpr(DP_CMP, 1, 0, RLR, op == TEAK_ALB_TST0 ? R12 : R7);
			tj_dpi(DP_MOV, 0, RLR, 0, 0);
			tj_dpi_c(C_EQ, DP_MOV, 0, RLR, 0, 1);
			tj_strb(RLR, RCORE, TJ_S(fz));
			return;
		default:
			break;
	}
	(void) inline_register;
	if (live & (FZ | FM)) {
		tj_dpi(DP_CMP, 1, 0, R1, 0);
		tj_dpi(DP_MOV, 0, RLR, 0, 0);
		tj_dpi_c(C_EQ, DP_MOV, 0, RLR, 0, 1);
		tj_strb(RLR, RCORE, TJ_S(fz));
		tj_ubfx(RLR, R1, 15, 1);
		tj_strb(RLR, RCORE, TJ_S(fm));
	}
}

/* ---------------------------------------------------------------------------------------------- flags model */
/* flags read / written (unconditionally) by a natively translated instruction; fallback: reads all, writes none */
static void tj_flag_effects(const teak_insn_t *in, uint32_t *reads, uint32_t *writes) {
	uint32_t r = FALL, w = 0;

	switch (in->opcode) {
		case TEAK_OP_NOP:
		case TEAK_OP_EINT:
		case TEAK_OP_DINT:
		case TEAK_OP_LOAD_STEPI:
		case TEAK_OP_LOAD_STEPJ:
		case TEAK_OP_LOAD_PRODUCT_SHIFT:
		case TEAK_OP_CALL_ACCUMULATOR:
		case TEAK_OP_REPEAT_IMMEDIATE:
		case TEAK_OP_MODIFY_RN:
		case TEAK_OP_PUSH_IMMEDIATE:
		case TEAK_OP_PUSH_REGISTER:
		case TEAK_OP_MOV_REGISTER_DATA_RN_STEP:
		case TEAK_OP_MOV_REGISTER_DATA_IMM8:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_IMM16:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET7:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET16:
			r = 0;
			break;
		case TEAK_OP_MOV_DATA_IMM16_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_IMM8_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_R7_OFFSET16_ACCUMULATOR:
		case TEAK_OP_MOV_IMM8_ACCUMULATOR_LOW:
		case TEAK_OP_MOV_ACCUMULATOR_ACCUMULATOR:
		case TEAK_OP_MOV_REGISTER_B_ACCUMULATOR:
		case TEAK_OP_MOV_IMM_B_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_RN_STEP_B_ACCUMULATOR:
		case TEAK_OP_SWAP_ACCUMULATORS:
			r = 0;
			w = FZ | FM | FN | FE;
			break;
		case TEAK_OP_MOV_REGISTER_REGISTER:
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
		case TEAK_OP_MOV_IMM_REGISTER:
		case TEAK_OP_MOV_SHORT_REGISTER:
		case TEAK_OP_MOV_DATA_IMM8_REGISTER:
		case TEAK_OP_POP_REGISTER: {
			uint8_t reg = in->opcode == TEAK_OP_MOV_REGISTER_REGISTER ? in->destination_register_code :
				in->register_code;
			r = 0;
			if (reg == 24 || reg == 25 || tj_is_half(reg))
				w = FZ | FM | FN | FE;
			break;
		}
		case TEAK_OP_MULTIPLY_DUAL_RN:
		case TEAK_OP_MULTIPLY_RN_STEP:
		case TEAK_OP_MULTIPLY_REGISTER:
		case TEAK_OP_MULTIPLY_IMMEDIATE:
		case TEAK_OP_MULTIPLY_DATA_IMM8:
		case TEAK_OP_MULTIPLY_RN_IMMEDIATE:
			r = 0;
			w = tj_multiply_writes(in->multiply_operation);
			break;
		case TEAK_OP_ALU_IMMEDIATE_ACCUMULATOR:
		case TEAK_OP_ALU_DATA_IMM8_ACCUMULATOR:
		case TEAK_OP_ALU_DATA_IMM16_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET16_ACCUMULATOR:
		case TEAK_OP_ALU_RN_STEP_ACCUMULATOR:
		case TEAK_OP_ALU_REGISTER_ACCUMULATOR:
			r = 0;
			w = tj_alu_writes(in->alu_operation);
			break;
		case TEAK_OP_MODA4_ACCUMULATOR:
		case TEAK_OP_MODB3_ACCUMULATOR:
			r = tj_cond_reads(in->condition);
			if (in->moda_operation == TEAK_MODA_RESERVED)
				break;
			if (in->moda_operation == TEAK_MODA_ROR || in->moda_operation == TEAK_MODA_ROL)
				r |= FC;
			if (in->condition == TEAK_COND_TRUE)
				w = FZ | FM | FN | FE;
			if (in->condition == TEAK_COND_TRUE && in->moda_operation >= TEAK_MODA_NEG &&
				in->moda_operation != TEAK_MODA_CLRR && in->moda_operation != TEAK_MODA_COPY &&
				in->moda_operation != TEAK_MODA_NOT)
				w |= FC | FV;
			if (in->condition == TEAK_COND_TRUE && in->moda_operation <= TEAK_MODA_SHL4)
				w |= FC;
			break;
		case TEAK_OP_SHIFT_IMMEDIATE:
			r = 0;
			w = FZ | FM | FN | FE | FC;
			break;
		case TEAK_OP_LIMIT_ACCUMULATOR:
			r = 0;
			w = FZ | FM | FN | FE;
			break;
		case TEAK_OP_ALB_DATA_IMM8:
		case TEAK_OP_ALB_RN_STEP:
		case TEAK_OP_ALB_REGISTER:
			r = 0;
			if (in->alb_operation == TEAK_ALB_TST0 || in->alb_operation == TEAK_ALB_TST1)
				w = FZ;
			else if (in->alb_operation == TEAK_ALB_ADDV || in->alb_operation == TEAK_ALB_CMPV ||
				in->alb_operation == TEAK_ALB_SUBV)
				w = FZ | FM | FC;
			else
				w = FZ | FM;
			break;
		case TEAK_OP_TSTB_REGISTER:
		case TEAK_OP_TSTB_RN_STEP:
		case TEAK_OP_TSTB_IMM8:
		case TEAK_OP_TEST_ACCUMULATOR_DATA_IMM8:
			r = 0;
			w = FZ;
			break;
		case TEAK_OP_BRANCH_ABSOLUTE:
		case TEAK_OP_BRANCH_RELATIVE:
		case TEAK_OP_CALL_ABSOLUTE:
		case TEAK_OP_CALL_RELATIVE:
		case TEAK_OP_RETURN:
			r = tj_cond_reads(in->condition);
			break;
		default:
			break;
	}
	if (in->register_code == 8 || in->destination_register_code == 8)
		r = FALL;	/* st0 packs all flags */
	*reads = r;
	*writes = w;
}

/* product shift may change (conservative) */
static bool tj_may_write_ps(const teak_insn_t *in) {
	switch (in->opcode) {
		case TEAK_OP_LOAD_PRODUCT_SHIFT:
		case TEAK_OP_CONTEXT_RESTORE:
		case TEAK_OP_CONTEXT_STORE:
			return true;
		default:
			return in->register_code == 9 || in->destination_register_code == 9;
	}
}

/* ---------------------------------------------------------------------------------------------- instructions */
/* r0..r3, r7..r11, lr free at entry; returns false (nothing usable emitted) if not supported natively */
static bool tj_insn(tj_ctx_t *c, const teak_insn_t *in, uint32_t live) {
	uint16_t next_pc = insn_end(in);

	switch (in->opcode) {
		case TEAK_OP_NOP:
			return true;

		case TEAK_OP_LIMIT_ACCUMULATOR:	/* lim: clamp to 32 bits, flm |= clamped */
			tj_ldrd(R8, RCORE, tj_a_off(in->source_accumulator));
			tj_dpr_c(C_AL, DP_CMP, 1, 0, R9, R8, SH_ASR, 31);
			tj_dpi_c(C_NE, DP_MOV, 0, R7, 0, 1);
			tj_ldst_c(C_NE, false, true, R7, RCORE, TJ_S(flm));
			tj_dpi_c(C_NE, DP_MVN, 0, R7, 0, 0x80000000U);
			tj_dpr_c(C_NE, DP_EOR, 0, R8, R7, R9, SH_ASR, 31);
			tj_dpr_c(C_NE, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
			tj_flags64(R8, R9, live);
			tj_strd(R8, RCORE, tj_a_off(in->destination_accumulator));
			return true;

		case TEAK_OP_LOAD_STEPI:
		case TEAK_OP_LOAD_STEPJ: {	/* the step, then the modulo table of its group (C, without exec_insn) */
			_Static_assert(offsetof(teak_tcg_core_t, state) == 0, "state first");
			bool j = in->opcode == TEAK_OP_LOAD_STEPJ;
			tj_mov32(R0, (uint8_t) in->immediate);
			tj_strb(R0, RCORE, j ? TJ_S(stepj) : TJ_S(stepi));
			tj_mov(R0, RCORE);
			tj_dpi(DP_MOV, 0, R1, 0, j);
			tj_call((const void *) teak_update_modulo_steps_group);
			return true;
		}

		case TEAK_OP_EINT:
		case TEAK_OP_DINT:
			tj_dpi(DP_MOV, 0, R0, 0, in->opcode == TEAK_OP_EINT);
			tj_strb(R0, RCORE, TJ_S(ie));
			return true;

		case TEAK_OP_REPEAT_IMMEDIATE:
			tj_mov32(R0, in->immediate);
			tj_strh(R0, RCORE, TJ_S(repc));
			tj_dpi(DP_MOV, 0, R0, 0, 1);
			tj_strb(R0, RCORE, TJ_S(repeat_active));
			return true;

		case TEAK_OP_MODIFY_RN:
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_ldrh(R0, RCORE, tj_r_off(in->address_register));
			tj_dpi(DP_CMP, 1, 0, R0, 0);
			tj_dpi(DP_MOV, 0, R0, 0, 0);
			tj_dpi_c(C_EQ, DP_MOV, 0, R0, 0, 1);
			tj_strb(R0, RCORE, TJ_S(fr));
			return true;

		case TEAK_OP_MOV_REGISTER_DATA_RN_STEP: {
			uint8_t reg = in->register_code;
			if (reg <= 7) {
				tj_ldrh(R1, RCORE, reg < 6 ? tj_r_off(reg) : reg == 6 ? tj_r_off(7) : TJ_S(y));
			} else if (!tj_is_half(reg)) {
				if (!tj_read_reg(c, R1, reg, true))
					return false;
			} else if (tj_c.mode_known && tj_c.core->state.sat) {
				tj_c.guards |= 1U << TJ_G_SAT;
				tj_ldrh(R1, RCORE, tj_half_high(reg) ? tj_half_acc_off(reg) + 2 : tj_half_acc_off(reg));
			} else {
				tj_ldrd(R8, RCORE, tj_half_acc_off(reg));
				tj_saturate(R8, R9, TJ_S(sat));
				if (tj_half_high(reg))
					tj_ubfx(R1, R8, 16, 16);
				else
					tj_uxth(R1, R8);
			}
			tj_rn_defer = true;
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_dwrite(c, R0, R1, R2);
			tj_rn_commit(R0);
			return true;
		}

		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER: {
			uint8_t reg = in->register_code;
			if (reg == 12 || !(reg <= 7 || reg == 13 || reg == 31 || reg == 24 || reg == 25 || tj_is_half(reg)))
				return false;
			tj_rn_defer = true;
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_rn_commit(R0);
			return tj_write_reg(c, reg, R1, live);
		}

		case TEAK_OP_MOV_DATA_RN_STEP_B_ACCUMULATOR:
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_sxth(R8, R1);
			tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
			tj_flags64(R8, R9, live);
			tj_strd(R8, RCORE, TJ_S(b) + 8 * (in->accumulator_index & 1));
			return true;

		case TEAK_OP_MOV_REGISTER_REGISTER: {
			uint8_t src = in->register_code, dst = in->destination_register_code;
			bool a_dst = dst >= 24 && dst <= 29, b_dst = dst >= 16 && dst <= 19;
			if (dst == 12)
				return false;
			if (src == 11) {
				if (!a_dst || !tj_shifted_product(c, R8, R9))
					return false;
				tj_flags64(R8, R9, live);
				tj_strd(R8, RCORE, tj_a_off(dst));
				return true;
			}
			if ((src == 24 || src == 25) && (a_dst || b_dst)) {
				tj_ldrd(R8, RCORE, tj_a_off(src));
				tj_flags64(R8, R9, live);
				tj_strd(R8, RCORE, dst < 20 ? TJ_S(b) + 8 * (dst & 1) : tj_a_off(dst));
				return true;
			}
			if (!tj_read_reg(c, R1, src, true)) {
				if (src > 31)
					return false;
				tj_mov(R0, RCORE);	/* st0..st2, mod/step, ext, lc: tcg_mov_read_register */
				tj_dpi(DP_MOV, 0, R1, 0, src);
				tj_call((const void *) tj_reg_read_c);
				tj_uxth(R1, R0);
			}
			if (tj_write_reg(c, dst, R1, live))
				return true;
			if (dst > 31 || dst == 11)
				return false;
			tj_mov(R2, R1);	/* tcg_mov_write_register == tcg_write_register for these */
			tj_mov(R0, RCORE);
			tj_dpi(DP_MOV, 0, R1, 0, dst);
			tj_call((const void *) tj_reg_write_c);
			return true;
		}

		/* el71-native: the DSP interrupt handlers' context moves (~150000 a second under AAC went through C) */
		case TEAK_OP_MOV_MIXP_REGISTER:
			if (in->destination_register_code == 12)
				return true;	/* no effect (the interpreter skips it too) */
			tj_ldrh(R1, RCORE, TJ_S(mixp));
			return tj_write_reg(c, in->destination_register_code, R1, live);

		case TEAK_OP_MOV_REGISTER_MIXP:
			if (in->special_register != TEAK_SPECIAL_MIXP)
				return false;
			if (in->register_code == 12)
				tj_mov32(R1, insn_end(in));
			else if (in->register_code == 11 || !tj_read_reg(c, R1, in->register_code, true))
				return false;
			tj_strh(R1, RCORE, TJ_S(mixp));
			return true;

		case TEAK_OP_MOV_SPECIAL_ACCUMULATOR: {
			int off;
			switch (in->special_register) {
				case TEAK_SPECIAL_REPC: off = TJ_S(repc); break;
				case TEAK_SPECIAL_DVM: off = TJ_S(dvm); break;
				case TEAK_SPECIAL_X0: off = TJ_S(x); break;
				case TEAK_SPECIAL_MIXP: off = TJ_S(mixp); break;
				default: return false;
			}
			tj_ldrh(R8, RCORE, off);
			tj_sxth(R8, R8);
			tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
			tj_flags64(R8, R9, live);
			tj_strd(R8, RCORE, tj_acc_off(in->destination_accumulator));
			return true;
		}

		case TEAK_OP_MOV_ACCUMULATOR_LOW_SPECIAL: {
			static const uint8_t low_registers[] = { 18, 19, 26, 27 };
			int off;
			switch (in->special_register) {
				case TEAK_SPECIAL_DVM: off = TJ_S(dvm); break;
				case TEAK_SPECIAL_X0: off = TJ_S(x); break;
				case TEAK_SPECIAL_MIXP: off = TJ_S(mixp); break;
				default: return false;
			}
			if (in->source_accumulator > 3 || !tj_read_reg(c, R1, low_registers[in->source_accumulator], true))
				return false;
			tj_strh(R1, RCORE, off);
			return true;
		}

		case TEAK_OP_MOV_REGISTER_B_ACCUMULATOR:
			if (in->register_code == 24 || in->register_code == 25) {
				tj_ldrd(R8, RCORE, tj_a_off(in->register_code));
			} else {
				if (in->register_code == 11 || !tj_read_reg(c, R1, in->register_code, true))
					return false;
				tj_sxth(R8, R1);
				tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
			}
			tj_flags64(R8, R9, live);
			tj_strd(R8, RCORE, TJ_S(b) + 8 * (in->accumulator_index & 1));
			return true;

		case TEAK_OP_MOV_ACCUMULATOR_ACCUMULATOR:
			tj_ldrd(R8, RCORE, tj_acc_off(in->source_accumulator));
			tj_flags64(R8, R9, live);
			tj_strd(R8, RCORE, tj_acc_off(in->destination_accumulator));
			return true;

		case TEAK_OP_MOV_IMM_B_ACCUMULATOR:
			tj_mov32(R8, (uint32_t) (int32_t) (int16_t) in->expansion);
			tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
			tj_flags64(R8, R9, live);
			tj_strd(R8, RCORE, TJ_S(b) + 8 * (in->accumulator_index & 1));
			return true;

		case TEAK_OP_MOV_IMM_REGISTER:
		case TEAK_OP_MOV_SHORT_REGISTER:
		case TEAK_OP_MOV_IMM8_ACCUMULATOR_LOW: {
			uint8_t reg = in->opcode == TEAK_OP_MOV_IMM8_ACCUMULATOR_LOW ? 26 + in->accumulator_index :
				in->register_code;
			uint16_t v = in->opcode == TEAK_OP_MOV_IMM_REGISTER ? in->expansion : in->immediate;
			if (in->opcode != TEAK_OP_MOV_SHORT_REGISTER && reg >= 24 && reg <= 29) {
				/* mov_imm_accumulator */
				uint64_t acc = reg <= 25 ? ext16s(v) : reg <= 27 ? v : (uint64_t) ((int64_t) (int16_t) v * 0x10000);
				tj_mov32(R8, (uint32_t) acc);
				tj_mov32(R9, (uint32_t) (acc >> 32));
				tj_flags64(R8, R9, live);
				tj_strd(R8, RCORE, tj_a_off(reg));
				return true;
			}
			if (in->opcode == TEAK_OP_MOV_IMM_REGISTER && reg >= 20 && reg <= 23) {
				tj_mov32(R1, v);
				tj_strh(R1, RCORE, TJ_S(extension) + 2 * (reg - 20));
				return true;
			}
			if (reg == 12)
				return false;
			if (in->opcode == TEAK_OP_MOV_IMM_REGISTER && ((reg >= 8 && reg <= 10) || reg == 14 || reg == 15)) {
				/* st0..st2, cfgi, cfgj: tcg_write_register (= mov_imm_register for these) without exec_insn */
				tj_mov(R0, RCORE);
				tj_dpi(DP_MOV, 0, R1, 0, reg);
				tj_mov32(R2, v);
				tj_call((const void *) tj_reg_write_c);
				return true;
			}
			tj_mov32(R1, v);
			return tj_write_reg(c, reg, R1, live);
		}

		case TEAK_OP_MOV_DATA_IMM8_REGISTER:
			if (in->register_code == 12 || !(in->register_code <= 7 || in->register_code == 13 ||
				in->register_code == 31 || in->register_code == 24 || in->register_code == 25 ||
				tj_is_half(in->register_code)))
				return false;
			tj_ldrb(R0, RCORE, TJ_S(page));
			tj_dpr_c(C_AL, DP_MOV, 0, R0, 0, R0, SH_LSL, 8);
			tj_dpi(DP_ORR, 0, R0, R0, in->memory_address);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			return tj_write_reg(c, in->register_code, R1, live);

		case TEAK_OP_MOV_REGISTER_DATA_IMM8:
			if (!tj_read_reg(c, R1, in->register_code, true))
				return false;
			tj_ldrb(R0, RCORE, TJ_S(page));
			tj_dpr_c(C_AL, DP_MOV, 0, R0, 0, R0, SH_LSL, 8);
			tj_dpi(DP_ORR, 0, R0, R0, in->memory_address);
			tj_dwrite(c, R0, R1, R2);
			return true;

		case TEAK_OP_MOV_DATA_IMM8_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_IMM16_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_R7_OFFSET16_ACCUMULATOR: {
			int off;
			if (in->opcode == TEAK_OP_MOV_DATA_IMM8_ACCUMULATOR) {
				tj_ldrb(R0, RCORE, TJ_S(page));
				tj_dpr_c(C_AL, DP_MOV, 0, R0, 0, R0, SH_LSL, 8);
				tj_dpi(DP_ORR, 0, R0, R0, in->memory_address);
				off = tj_acc_off(in->destination_accumulator);
			} else if (in->opcode == TEAK_OP_MOV_DATA_IMM16_ACCUMULATOR) {
				tj_mov32(R0, in->expansion);
				off = tj_a_off(in->accumulator_index);
			} else {
				tj_ldrh(R0, RCORE, tj_r_off(7));
				tj_addi(R0, R0, in->memory_offset);
				tj_uxth(R0, R0);
				off = tj_a_off(in->accumulator_index);
			}
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_sxth(R8, R1);
			tj_dpr_c(C_AL, DP_MOV, 0, R9, 0, R8, SH_ASR, 31);
			tj_flags64(R8, R9, live);
			tj_strd(R8, RCORE, off);
			return true;
		}

		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_IMM16:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET7:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET16:
			if (in->opcode == TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_IMM16) {
				tj_mov32(R0, in->expansion);
			} else {
				tj_ldrh(R0, RCORE, tj_r_off(7));
				tj_addi(R0, R0, in->memory_offset);
				tj_uxth(R0, R0);
			}
			tj_ldrd(R8, RCORE, tj_a_off(in->accumulator_index));
			tj_saturate(R8, R9, TJ_S(sat));
			tj_uxth(R1, R8);
			tj_dwrite(c, R0, R1, R2);
			return true;

		case TEAK_OP_PUSH_REGISTER:
		case TEAK_OP_PUSH_IMMEDIATE:
			if (in->opcode == TEAK_OP_PUSH_IMMEDIATE) {
				tj_mov32(R1, in->expansion);
			} else if (!tj_read_reg(c, R1, in->register_code, true)) {
				if (in->register_code == 12 || in->register_code > 31)
					return false;
				tj_mov(R0, RCORE);
				tj_dpi(DP_MOV, 0, R1, 0, in->register_code);
				tj_call((const void *) tj_reg_read_c);	/* st0..st2, p, mod/step, lc, ext: the interpreter's read */
				tj_uxth(R1, R0);
			}
			tj_ldrh(R0, RCORE, TJ_S(sp));
			tj_dpi(DP_SUB, 0, R0, R0, 1);
			tj_uxth(R0, R0);
			tj_dwrite(c, R0, R1, R2);
			tj_strh(R0, RCORE, TJ_S(sp));
			return true;

		case TEAK_OP_POP_REGISTER: {
			uint8_t reg = in->register_code;
			bool direct = reg <= 7 || reg == 13 || reg == 31 || reg == 24 || reg == 25 || tj_is_half(reg);
			if (reg == 12 || reg > 31)
				return false;
			tj_ldrh(R0, RCORE, TJ_S(sp));
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_dpi(DP_ADD, 0, R0, R0, 1);
			tj_strh(R0, RCORE, TJ_S(sp));
			if (reg == 13)
				return true;
			if (!direct) {	/* st0..st2, p, mod/step, ext, lc: tcg_write_register (reg_write of exec_insn) */
				tj_mov(R2, R1);
				tj_mov(R0, RCORE);
				tj_dpi(DP_MOV, 0, R1, 0, reg);
				tj_call((const void *) tj_reg_write_c);
				return true;
			}
			return tj_write_reg(c, reg, R1, live);
		}

		case TEAK_OP_LOAD_PRODUCT_SHIFT:
			tj_dpi(DP_MOV, 0, R0, 0, (uint8_t) in->immediate);
			tj_strb(R0, RCORE, TJ_S(product_shift));
			return true;

		case TEAK_OP_CALL_ACCUMULATOR:
			tj_push_pc(c, next_pc);
			tj_ldrh(R1, RCORE, tj_a_off(in->accumulator_index));
			tj_str(R1, RCORE, TJ_S(pc));
			tj_dpi(DP_MOV, 0, R12, 0, TEAK_EXIT_BRANCH);
			tj_str(R12, RCORE, TJ_S(exit_reason));
			return true;

		case TEAK_OP_MULTIPLY_DUAL_RN: {
			bool d = in->y_address_register != in->address_register;	/* same Rn: the second step sees the first */
			if (tj_mul_native(c, in)) {	/* the instruction will be translated: x / y are stored again */
				tj_rc_forget(TJ_S(y), 2);
				tj_rc_forget(TJ_S(x), 2);
			}
			tj_rn_defer = d;
			tj_rn_address(R0, in->y_address_register, in->y_step, false);
			tj_rn_defer = d;
			tj_rn_address(R1, in->address_register, in->step, false);
			tj_dread_yx(c);
			tj_strh(R2, RCORE, TJ_S(y));
			tj_y_reg = R2;	/* r2 survives the accumulate part (r7-r12, lr) */
			bool ok = tj_multiply_operation(c, in, in->multiply_operation, R3, live);
			tj_rn_commit(R0);	/* r0, r1 survive it too */
			tj_rn_commit(R1);
			return ok;
		}

		case TEAK_OP_MULTIPLY_RN_STEP: {
			tj_rn_defer = true;
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_dread(c, R3, R0, TEAK_DATA_SPACE_ALL);
			bool ok = tj_multiply_operation(c, in, in->multiply_operation, R3, live);
			tj_rn_commit(R0);
			return ok;
		}

		case TEAK_OP_MULTIPLY_DATA_IMM8:	/* x = [page:imm8] */
			tj_ldrb(R0, RCORE, TJ_S(page));
			tj_dpr_c(C_AL, DP_MOV, 0, R0, 0, R0, SH_LSL, 8);
			tj_dpi(DP_ORR, 0, R0, R0, in->memory_address);
			tj_dread(c, R3, R0, TEAK_DATA_SPACE_ALL);
			return tj_multiply_operation(c, in, in->multiply_operation, R3, live);

		case TEAK_OP_MULTIPLY_RN_IMMEDIATE:
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_dread(c, R2, R0, TEAK_DATA_SPACE_ALL);
			tj_strh(R2, RCORE, TJ_S(y));
			tj_mov32(R3, in->expansion);
			return tj_multiply_operation(c, in, in->multiply_operation, R3, live);

		case TEAK_OP_MULTIPLY_IMMEDIATE:
			tj_mov32(R3, (uint16_t) (int16_t) (int8_t) in->immediate);
			return tj_multiply_operation(c, in, in->multiply_operation, R3, live);

		case TEAK_OP_MULTIPLY_REGISTER:
			if (!tj_read_reg(c, R3, in->register_code, true))
				return false;
			return tj_multiply_operation(c, in, in->multiply_operation, R3, live);

		case TEAK_OP_ALU_RN_STEP_ACCUMULATOR: {
			tj_rn_defer = true;
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_rn_commit(R0);
			return tj_alu_value16(c, in, R1, live);
		}

		case TEAK_OP_ALU_DATA_IMM8_ACCUMULATOR:
			tj_ldrb(R0, RCORE, TJ_S(page));
			tj_dpr_c(C_AL, DP_MOV, 0, R0, 0, R0, SH_LSL, 8);
			tj_dpi(DP_ORR, 0, R0, R0, in->memory_address);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			return tj_alu_value16(c, in, R1, live);

		case TEAK_OP_ALU_DATA_IMM16_ACCUMULATOR:
			tj_mov32(R0, in->expansion);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			return tj_alu_value16(c, in, R1, live);

		case TEAK_OP_ALU_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET16_ACCUMULATOR:
			tj_ldrh(R0, RCORE, tj_r_off(7));
			tj_addi(R0, R0, in->memory_offset);
			tj_uxth(R0, R0);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			return tj_alu_value16(c, in, R1, live);

		case TEAK_OP_ALU_REGISTER_ACCUMULATOR: {
			teak_alu_operation_t op = in->alu_operation;
			uint8_t reg = in->register_code;
			if (op == TEAK_ALU_TST0 || op == TEAK_ALU_TST1) {
				if (reg == 11 || !tj_read_reg(c, R1, reg, true))
					return false;
				tj_acc_test(in->accumulator_index, op == TEAK_ALU_TST1, R1);
				return true;
			}
			if (tcg_alu_uses_multiply(op)) {
				if (reg == 11 || !tj_read_reg(c, R1, reg, true))
					return false;
				return tj_alu_multiply(c, in, R1, live);
			}
			if (reg == 11) {
				if (!tj_shifted_product(c, R8, R9))
					return false;
				tj_opnd_canon = true;
			} else if (reg == 24 || reg == 25) {
				tj_ldrd(R8, RCORE, tj_a_off(reg));
			} else {
				if (!tj_read_reg(c, R1, reg, true))
					return false;
				tj_alu_operand16(R1, op);
				tj_opnd_canon = true;
			}
			return tj_alu_acc(c, in->accumulator_index, op, live);
		}

		case TEAK_OP_ALU_IMMEDIATE_ACCUMULATOR: {
			teak_alu_operation_t op = in->alu_operation;
			if (op == TEAK_ALU_TST0 || op == TEAK_ALU_TST1) {
				tj_mov32(R1, in->immediate);
				tj_acc_test(in->accumulator_index, op == TEAK_ALU_TST1, R1);
				return true;
			}
			if (tcg_alu_uses_multiply(op))
				return false;
			tj_mov32(R8, (uint32_t) in->alu_operand);
			tj_mov32(R9, (uint32_t) (in->alu_operand >> 32));
			if (op == TEAK_ALU_AND && in->words == 1)
				tj_ldrh(R1, RCORE, tj_a_off(in->accumulator_index));	/* preserved bits 8..15 */
			if (!tj_alu_acc(c, in->accumulator_index, op, live))
				return false;
			if (op == TEAK_ALU_AND && in->words == 1) {
				tj_dpi(DP_AND, 0, R1, R1, 0xFF00U);
				tj_dpi(DP_BIC, 0, R10, R10, 0xFF00U);
				tj_dpr(DP_ORR, 0, R10, R10, R1);
				tj_strd(R10, RCORE, tj_a_off(in->accumulator_index));
			}
			return true;
		}

		case TEAK_OP_MODA4_ACCUMULATOR:
		case TEAK_OP_MODB3_ACCUMULATOR: {
			int off = in->opcode == TEAK_OP_MODB3_ACCUMULATOR ? TJ_S(b) + 8 * (in->accumulator_index & 1) :
				tj_a_off(in->accumulator_index);
			uint32_t *skip = NULL;
			int cc;
			teak_moda_operation_t op = in->moda_operation;
			if (op == TEAK_MODA_RESERVED)
				return true;
			switch (op) {
				case TEAK_MODA_CLR: case TEAK_MODA_CLRR: case TEAK_MODA_NOT: case TEAK_MODA_NEG:
				case TEAK_MODA_RND: case TEAK_MODA_PACR: case TEAK_MODA_INC: case TEAK_MODA_DEC:
				case TEAK_MODA_COPY: case TEAK_MODA_SHR: case TEAK_MODA_SHR4: case TEAK_MODA_SHL:
				case TEAK_MODA_SHL4:
					break;
				default:
					return false;
			}
			if (op == TEAK_MODA_PACR && c->ps < 0)
				return false;
			cc = tj_cond(in->condition);
			if (cc < 0)
				return false;
			if (cc != C_AL)
				skip = tj_b_c(tj_inv(cc), NULL);
			if (in->condition != TEAK_COND_TRUE)
				live = FALL;
			/* value = acc & MASK in (r10, r11) */
			if (op == TEAK_MODA_PACR) {
				tj_shifted_product(c, R10, R11);
			} else {
				tj_ldrd(R10, RCORE, off);
			}
			tj_dpi(DP_AND, 0, R11, R11, 0xF);
			switch (op) {
				case TEAK_MODA_SHR:
					tj_shift_value(-1, live);
					break;
				case TEAK_MODA_SHR4:
					tj_shift_value(-4, live);
					break;
				case TEAK_MODA_SHL:
					tj_shift_value(1, live);
					break;
				case TEAK_MODA_SHL4:
					tj_shift_value(4, live);
					break;
				case TEAK_MODA_CLR:
					tj_dpi(DP_MOV, 0, R10, 0, 0);
					tj_dpi(DP_MOV, 0, R11, 0, 0);
					break;
				case TEAK_MODA_CLRR:
					tj_dpi(DP_MOV, 0, R10, 0, 0x8000);
					tj_dpi(DP_MOV, 0, R11, 0, 0);
					break;
				case TEAK_MODA_NOT:
					tj_dpr(DP_MVN, 0, R10, 0, R10);
					tj_dpr(DP_MVN, 0, R11, 0, R11);
					break;
				case TEAK_MODA_COPY:
					tj_ldrd(R10, RCORE, tj_a_off(in->accumulator_index ^ 1U));
					break;
				case TEAK_MODA_NEG:
					/* fc0 = value != 0; fv = value == SIGN; fvl |= fv */
					tj_dpr(DP_ORR, 1, R7, R10, R11);
					tj_dpi(DP_MOV, 0, R7, 0, 0);
					tj_dpi_c(C_NE, DP_MOV, 0, R7, 0, 1);
					if (live & FC)
						tj_strb(R7, RCORE, TJ_S(fc0));
					tj_dpi(DP_CMP, 1, 0, R10, 0);
					tj_dpi_c(C_EQ, DP_CMP, 1, 0, R11, 8);
					tj_dpi(DP_MOV, 0, R7, 0, 0);
					tj_dpi_c(C_EQ, DP_MOV, 0, R7, 0, 1);
					if (live & FV)
						tj_strb(R7, RCORE, TJ_S(fv));
					tj_sticky(TJ_S(fvl), R7);
					tj_dpi(DP_RSB, 1, R10, R10, 0);
					tj_dpi(DP_RSC, 0, R11, R11, 0);
					break;
				case TEAK_MODA_RND:
				case TEAK_MODA_PACR:
					/* + 0x8000; fc0 = bit 36; fv = !v35 & r35 */
					tj_mov(RLR, R11);
					tj_dpi(DP_ADD, 1, R10, R10, 0x8000);
					tj_dpi(DP_ADC, 0, R11, R11, 0);
					if (live & FC) {
						tj_ubfx(R7, R11, 4, 1);
						tj_strb(R7, RCORE, TJ_S(fc0));
					}
					tj_dpr(DP_BIC, 0, R7, R11, RLR);
					tj_ubfx(R7, R7, 3, 1);
					if (live & FV)
						tj_strb(R7, RCORE, TJ_S(fv));
					tj_sticky(TJ_S(fvl), R7);
					break;
				case TEAK_MODA_INC:
				case TEAK_MODA_DEC: {
					/* inc: fc0 = value == MASK, fv = value == MAX; dec: fc0 = value == 0, fv = value == SIGN */
					bool inc = op == TEAK_MODA_INC;
					if (inc) {
						tj_dpi(DP_CMN, 1, 0, R10, 1);	/* lo == 0xFFFFFFFF */
						tj_dpi_c(C_EQ, DP_CMP, 1, 0, R11, 0xF);
					} else {
						tj_dpi(DP_CMP, 1, 0, R10, 0);
						tj_dpi_c(C_EQ, DP_CMP, 1, 0, R11, 0);
					}
					tj_dpi(DP_MOV, 0, R7, 0, 0);
					tj_dpi_c(C_EQ, DP_MOV, 0, R7, 0, 1);
					if (live & FC)
						tj_strb(R7, RCORE, TJ_S(fc0));
					if (inc) {
						tj_dpi(DP_CMN, 1, 0, R10, 1);
						tj_dpi_c(C_EQ, DP_CMP, 1, 0, R11, 7);
					} else {
						tj_dpi(DP_CMP, 1, 0, R10, 0);
						tj_dpi_c(C_EQ, DP_CMP, 1, 0, R11, 8);
					}
					tj_dpi(DP_MOV, 0, R7, 0, 0);
					tj_dpi_c(C_EQ, DP_MOV, 0, R7, 0, 1);
					if (live & FV)
						tj_strb(R7, RCORE, TJ_S(fv));
					tj_sticky(TJ_S(fvl), R7);
					if (inc) {
						tj_dpi(DP_ADD, 1, R10, R10, 1);
						tj_dpi(DP_ADC, 0, R11, R11, 0);
					} else {
						tj_dpi(DP_SUB, 1, R10, R10, 1);
						tj_dpi(DP_SBC, 0, R11, R11, 0);
					}
					break;
				}
				default:
					break;
			}
			tj_sbfx(R11, R11, 0, 4);
			tj_flags64(R10, R11, live);
			tj_strd(R10, RCORE, off);
			if (skip != NULL)
				tj_patch(skip, tjb.p);
			return true;
		}

		case TEAK_OP_ALB_DATA_IMM8:
		case TEAK_OP_ALB_RN_STEP: {
			teak_alb_operation_t op = in->alb_operation;
			bool modifies = tcg_alb_modifies_operand(op);
			uint32_t *miss1, *miss2 = NULL, *done;
			if (op > TEAK_ALB_SUBV)
				return false;
			if (in->opcode == TEAK_OP_ALB_DATA_IMM8) {
				tj_ldrb(R0, RCORE, TJ_S(page));
				tj_dpr_c(C_AL, DP_MOV, 0, R0, 0, R0, SH_LSL, 8);
				tj_dpi(DP_ORR, 0, R0, R0, in->memory_address);
			} else {
				tj_rn_address(R0, in->address_register, in->step, false);
			}
			tj_dpr_c(C_AL, DP_MOV, 0, R2, 0, R0, SH_LSR, 8);
			tj_ldr_rs(R3, RRD, R2, 2);
			tj_dpi(DP_CMP, 1, 0, R3, 0);
			/* diff mode: modifying forms always through the logged C path */
			miss1 = tj_b_c(c->diff && modifies ? C_AL : C_EQ, NULL);
			if (modifies) {
				tj_wtab(R2, R2);
				tj_dpi(DP_CMP, 1, 0, R2, 0);
				miss2 = tj_b_c(C_EQ, NULL);
			}
			tj_dpr_c(C_AL, DP_ADD, 0, R3, R3, R0, SH_LSL, 1);
			tj_ldrh(R1, R3, 0);
			tj_dpi(DP_MOV, 0, R12, 0, 0);
			tj_alb_result(op, in->expansion, live, false);
			if (modifies) {
				tj_dpr_c(C_AL, DP_ADD, 0, R2, R2, R0, SH_LSL, 1);
				tj_strh(R1, R2, 0);
			}
			done = tj_b_c(C_AL, NULL);
			tj_patch(miss1, tjb.p);
			if (miss2 != NULL)
				tj_patch(miss2, tjb.p);
			tj_mov(R1, R0);
			tj_mov(R0, RCORE);
			tj_mov32(R2, tj_packed(c));
			tj_mov32(R3, (uint32_t) op << 16 | in->expansion);
			tj_call((const void *) tj_alb_mem);
			tj_patch(done, tjb.p);
			c->access++;
			return true;
		}

		case TEAK_OP_ALB_REGISTER: {
			uint8_t reg = in->register_code;
			teak_alb_operation_t op = in->alb_operation;
			bool plain = reg <= 7 || reg == 13, half = tj_is_half(reg);
			if (op > TEAK_ALB_SUBV)
				return false;
			if ((reg >= 8 && reg <= 10) || reg == 14 || reg == 15) {	/* status / config: C without exec_insn */
				tj_mov(R0, RCORE);
				tj_dpi(DP_MOV, 0, R1, 0, reg);
				tj_mov32(R2, (uint32_t) op << 16 | in->expansion);
				tj_call((const void *) tj_alb_reg_c);
				return true;
			}
			if (!(plain || half))
				return false;
			if (!tj_read_reg(c, R1, reg, false))
				return false;
			tj_dpi(DP_MOV, 0, R12, 0, 0);
			tj_alb_result(op, in->expansion, live, true);
			if (!tcg_alb_modifies_operand(op))
				return true;
			if (plain) {
				tj_strh(R1, RCORE, reg == 13 ? TJ_S(sp) : reg < 6 ? tj_r_off(reg) : reg == 6 ? tj_r_off(7) : TJ_S(y));
			} else {
				int off = tj_half_acc_off(reg);
				tj_ldrd(R8, RCORE, off);
				if (tj_half_high(reg)) {
					tj_bfi(R8, R1, 16, 16);
				} else {
					tj_bfi(R8, R1, 0, 16);
				}
				tj_sbfx(R9, R9, 0, 4);
				tj_strd(R8, RCORE, off);
			}
			return true;
		}

		case TEAK_OP_SHIFT_IMMEDIATE:
			if (in->shift > 31 || in->shift < -31)
				return false;
			tj_ldrd(R10, RCORE, tj_acc_off(in->source_accumulator));
			tj_dpi(DP_AND, 0, R11, R11, 0xF);
			tj_shift_value(in->shift, live);
			tj_sbfx(R11, R11, 0, 4);
			tj_flags64(R10, R11, live);
			tj_strd(R10, RCORE, tj_acc_off(in->destination_accumulator));
			return true;

		case TEAK_OP_TSTB_REGISTER: {
			uint8_t reg = in->register_code;
			if (reg == 11) {
				if (!tj_shifted_product(c, R8, R9))
					return false;
				tj_mov(R1, R8);
			} else if (reg == 24) {
				tj_ldrh(R1, RCORE, tj_r_off(6));
			} else if (!tj_read_reg(c, R1, reg, false)) {
				return false;
			}
			tj_ubfx(R1, R1, in->bit_index, 1);
			tj_strb(R1, RCORE, TJ_S(fz));
			return true;
		}

		case TEAK_OP_TSTB_RN_STEP:
			tj_rn_address(R0, in->address_register, in->step, in->disable_modulo);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_ubfx(R1, R1, in->bit_index, 1);
			tj_strb(R1, RCORE, TJ_S(fz));
			return true;

		case TEAK_OP_TSTB_IMM8:
			tj_ldrb(R0, RCORE, TJ_S(page));
			tj_dpr_c(C_AL, DP_MOV, 0, R0, 0, R0, SH_LSL, 8);
			tj_dpi(DP_ORR, 0, R0, R0, in->memory_address);
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_ubfx(R1, R1, in->bit_index, 1);
			tj_strb(R1, RCORE, TJ_S(fz));
			return true;

		case TEAK_OP_SWAP_ACCUMULATORS: {
			static const uint8_t map[TEAK_SWAP_OPERATION_COUNT][5] = {
				[TEAK_SWAP_A0_B0] = { SB0, SA1, SA0, SB1, SB0 },
				[TEAK_SWAP_A0_B1] = { SB1, SA1, SB0, SA0, SB1 },
				[TEAK_SWAP_A1_B0] = { SA0, SB0, SA1, SB1, SB0 },
				[TEAK_SWAP_A1_B1] = { SA0, SB1, SB0, SA1, SB1 },
				[TEAK_SWAP_A0_B0_A1_B1] = { SB0, SB1, SA0, SA1, SB0 },
				[TEAK_SWAP_A0_B1_A1_B0] = { SB1, SB0, SA1, SA0, SB1 },
				[TEAK_SWAP_A0_TO_B0_TO_A1] = { SA0, SB0, SA0, SB1, SB0 },
				[TEAK_SWAP_A0_TO_B1_TO_A1] = { SA0, SB1, SB0, SA0, SB1 },
				[TEAK_SWAP_A1_TO_B0_TO_A0] = { SB0, SA1, SA1, SB1, SB0 },
				[TEAK_SWAP_A1_TO_B1_TO_A0] = { SB1, SA1, SB0, SA1, SB1 },
				[TEAK_SWAP_B0_TO_A0_TO_B1] = { SB0, SA1, SB0, SA0, SB0 },
				[TEAK_SWAP_B0_TO_A1_TO_B1] = { SA0, SB0, SB0, SA1, SB0 },
				[TEAK_SWAP_B1_TO_A0_TO_B0] = { SB1, SA1, SA0, SB1, SB1 },
				[TEAK_SWAP_B1_TO_A1_TO_B0] = { SA0, SB1, SA1, SB1, SB1 },
			};
			static const int pairs[4] = { R0, R2, R8, R10 };
			if (in->swap_operation >= TEAK_SWAP_OPERATION_COUNT)
				return false;
			const uint8_t *m = map[in->swap_operation];
			/* a0 a1 b0 b1 are at state offsets 0, 8, 16, 24: v[k] -> pair k */
			for (int k = 0; k < 4; k++)
				tj_ldrd(pairs[k], RCORE, TJ_S(a) + 8 * k);
			for (int k = 0; k < 4; k++)
				tj_strd(pairs[m[k]], RCORE, TJ_S(a) + 8 * k);
			tj_mov(R12, pairs[m[4]]);
			tj_mov(R1, pairs[m[4]] + 1);
			tj_mov(R0, R12);
			tj_flags64(R0, R1, live);
			return true;
		}

		case TEAK_OP_BRANCH_ABSOLUTE:
		case TEAK_OP_BRANCH_RELATIVE:
		case TEAK_OP_CALL_ABSOLUTE:
		case TEAK_OP_CALL_RELATIVE: {
			bool call = in->opcode == TEAK_OP_CALL_ABSOLUTE || in->opcode == TEAK_OP_CALL_RELATIVE;
			int cc = tj_cond(in->condition);
			if (cc < 0)
				return false;
			if (!call) {
				tj_set_pc_c(cc, in->branch_target, TEAK_EXIT_BRANCH);
				if (cc != C_AL)
					tj_set_pc_c(tj_inv(cc), next_pc, TEAK_EXIT_NONE);
				return true;
			}
			uint32_t *skip = NULL;
			if (cc != C_AL) {
				tj_set_pc_c(tj_inv(cc), next_pc, TEAK_EXIT_NONE);
				skip = tj_b_c(tj_inv(cc), NULL);
			}
			tj_push_pc(c, next_pc);
			tj_set_pc_c(C_AL, in->branch_target, TEAK_EXIT_BRANCH);
			if (skip != NULL)
				tj_patch(skip, tjb.p);
			return true;
		}

		case TEAK_OP_RETURN: {
			int cc = tj_cond(in->condition);
			uint32_t *skip = NULL, *skip2;
			if (cc < 0)
				return false;
			if (cc != C_AL) {
				tj_set_pc_c(tj_inv(cc), next_pc, TEAK_EXIT_NONE);
				skip = tj_b_c(tj_inv(cc), NULL);
			}
			/* pop_pc(0) */
			tj_ldrh(R0, RCORE, TJ_S(sp));
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_dpi(DP_ADD, 0, R0, R0, 1);
			tj_uxth(R0, R0);
			tj_ldrb(R7, RCORE, TJ_S(cpc));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			skip2 = tj_b_c(C_NE, NULL);
			tj_dread(c, R2, R0, TEAK_DATA_SPACE_ALL);
			tj_dpi(DP_ADD, 0, R0, R0, 1);
			tj_uxth(R0, R0);
			tj_dpr_c(C_AL, DP_ORR, 0, R1, R2, R1, SH_LSL, 16);
			tj_patch(skip2, tjb.p);
			tj_strh(R0, RCORE, TJ_S(sp));
			tj_str(R1, RCORE, TJ_S(pc));
			tj_dpi(DP_MOV, 0, R12, 0, TEAK_EXIT_BRANCH);
			tj_str(R12, RCORE, TJ_S(exit_reason));
			if (skip != NULL)
				tj_patch(skip, tjb.p);
			return true;
		}

		default:
			return false;
	}
}

static bool tj_is_branch(const teak_insn_t *in) {
	switch (in->opcode) {
		case TEAK_OP_BRANCH_ABSOLUTE:
		case TEAK_OP_BRANCH_RELATIVE:
		case TEAK_OP_CALL_ABSOLUTE:
		case TEAK_OP_CALL_RELATIVE:
		case TEAK_OP_CALL_ACCUMULATOR:
		case TEAK_OP_RETURN:
			return true;
		default:
			return false;
	}
}

/* one instruction: native or fallback; live = flags live after it */
static void tj_emit_one(tj_ctx_t *c, const teak_insn_t *in, uint32_t i, uint32_t live) {
	uint32_t *mark = tjb.p;
	unsigned nslow = c->nslow;
	int ps = c->ps;
	bool ps_used = c->ps_entry_used, ps_entry = c->ps_entry;
	uint32_t guards = c->guards;
	__typeof__(tjrc) rc = tjrc;

	c->in = in;
	c->i = i;
	c->access = 0;
	tj_pf_use = tj_pf_avail;	/* only the next instruction may use a forwarded product */
	tj_pf_avail = false;
	tj_y_reg = -1;
	tj_rn_defer = false;
	memset(tj_rn_deferred, 0, sizeof(tj_rn_deferred));
	if (tj_force_fallback || !tj_insn(c, in, live) || tjb.overflow) {
		if (tjb.overflow && tjb.p >= tjb.end)
			return;
		tjb.p = mark;
		tjb.overflow = false;
		tjrc = rc;
		c->nslow = nslow;
		c->ps = ps;
		c->ps_entry_used = ps_used;
		c->ps_entry = ps_entry;
		c->guards = guards;
		tj_pf_kill();
		tj_mov(R0, RCORE);
		tj_mov32(R1, (uint32_t) (uintptr_t) in);
		tj_mov32(R2, i);
		tj_call((const void *) tj_fallback);
		c->fallbacks++;
	}
	if (tj_pf_use && !tj_pf_avail && tj_insn_keeps_product(in))
		tj_pf_avail = true;	/* still in r8/r9 (nothing wrote them), p unchanged: pass it on */
	tj_pf_use = false;
	if (tj_may_write_mode(in))
		c->mode_known = false;
	if (in->opcode == TEAK_OP_LOAD_PRODUCT_SHIFT) {
		c->ps = in->immediate <= 3 ? in->immediate : -1;	/* the fallback stored it */
		c->ps_entry = false;
	} else if (tj_may_write_ps(in)) {
		c->ps = -1;
		c->ps_entry = false;
	}
}


/* rep fill fast path: X = mov REG, (rn)+- whose value does not depend on rn, plain (non-modulo) stepping known at
 * translation time, no block-repeat end; sets tj_c.rep_step */
static bool tj_rep_store_plan(tj_ctx_t *c, const iblock_t *b) {
	const teak_insn_t *x = b->instructions[b->instruction_count - 1];
	const teak_state_t *s0 = &c->core->state;
	uint8_t reg = x->register_code, ar = x->address_register;

	if (x->opcode != TEAK_OP_MOV_REGISTER_DATA_RN_STEP || b->ends_block_repeat || tj_force_fallback || !c->mode_known)
		return false;
	if (b->instruction_count == 2 && b->instructions[0]->opcode != TEAK_OP_REPEAT_IMMEDIATE)
		return false;
	if (!(reg <= 7 || tj_is_half(reg) || reg == 24 || reg == 25 || reg == 13 || reg == 31))
		return false;
	if (reg <= 7 && (reg < 6 ? reg : reg == 6 ? 7 : 8) == ar)
		return false;
	int32_t sv = 0;
	switch (x->step) {
		case TEAK_STEP_ZERO: sv = 0; break;
		case TEAK_STEP_INCREASE: sv = 1; break;
		case TEAK_STEP_DECREASE: sv = -1; break;
		default:
			sv = sextract32(ar < 4 ? s0->stepi : s0->stepj, 0, 7);
			c->guards |= 1U << (ar < 4 ? TJ_G_STEPI : TJ_G_STEPJ);
			break;
	}
	if (sv != 0 && !x->disable_modulo && ar < TEAK_MODULO_REGISTERS) {
		const teak_modulo_step_t *m = &s0->modulo_steps[ar][x->step - TEAK_STEP_INCREASE];
		c->guards |= 1U << TJ_G_MEN;
		if (s0->modulo_enable & BIT(ar))
			c->guards |= 1U << (ar < 4 ? TJ_G_MODI : TJ_G_MODJ);
		if (m->mask == 0) {
			sv = 0;
		} else if (m->mask != 0xFFFFU) {
			c->rep_mod = *m;	/* modulo addressing with constants */
			c->rep_step = sv;
			c->rep_modulo = true;
			return true;
		}
	}
	c->rep_step = sv;
	c->rep_modulo = false;
	return true;
}

/* r1 = the value mov REG, (rn) stores (as its template computes it) */
static void tj_rep_store_value(tj_ctx_t *c, uint8_t reg) {
	if (reg <= 7) {
		tj_ldrh(R1, RCORE, reg < 6 ? tj_r_off(reg) : reg == 6 ? tj_r_off(7) : TJ_S(y));
	} else if (tj_is_half(reg)) {
		if (c->mode_known && c->core->state.sat) {
			c->guards |= 1U << TJ_G_SAT;
			tj_ldrh(R1, RCORE, tj_half_high(reg) ? tj_half_acc_off(reg) + 2 : tj_half_acc_off(reg));
		} else {
			tj_ldrd(R8, RCORE, tj_half_acc_off(reg));
			tj_saturate(R8, R9, TJ_S(sat));
			if (tj_half_high(reg))
				tj_ubfx(R1, R8, 16, 16);
			else
				tj_uxth(R1, R8);
		}
	} else {
		tj_read_reg(c, R1, reg, true);
	}
}

/* ---------------------------------------------------------------------------------------------- block compile */
static bool tj_code_init(void) {
	void *m;

	if (tj_code != NULL)
		return true;
	m = mmap(NULL, TJ_CODE_BYTES, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (m == MAP_FAILED)
		return false;
	tj_code = m;
	tj_code_used = 0;
	return true;
}

static void tj_flush(void) {
	for (unsigned k = 0; k < TJ_HASH; k++) {
		free(tj_tab[k]);
		tj_tab[k] = NULL;
		tj_hits[k] = 0;
		tj_nojit[k] = 0;
	}
	tj_code_used = 0;
	tj_nlinks = 0;
	tj_epoch++;
	tj_want_link = NULL;
	teak_jit_stats[2]++;
}

enum { TJ_SHAPE_NONE, TJ_SHAPE_SIMPLE, TJ_SHAPE_REPEAT, TJ_SHAPE_TRANSFER };
static int tj_block_kind(const iblock_t *b) {
	if (b->instruction_count == 0)
		return TJ_SHAPE_NONE;
	if (b->simple)
		return TJ_SHAPE_SIMPLE;
	if (b->fetch_split || b->breaks_at_block_repeat_end || b->splits_block_repeat_end || b->splits_delayed_return_slot)
		return TJ_SHAPE_NONE;
	if ((b->iflags[0] & IF_TRANSFER) && !b->repeat_resume && b->instruction_count >= 2) {
		for (uint32_t i = 0; i < b->instruction_count; i++)
			if ((b->iflags[i] & IF_REPEAT) || (i != 0 && (b->iflags[i] & IF_TRANSFER)))
				return TJ_SHAPE_NONE;
		return TJ_SHAPE_TRANSFER;
	}
	for (uint32_t i = 0; i < b->instruction_count; i++)
		if (b->iflags[i] & IF_TRANSFER)
			return TJ_SHAPE_NONE;
	if (b->instruction_count == 2 && (b->iflags[0] & IF_REPEAT) && !b->repeat_resume && !(b->iflags[1] & IF_REPEAT))
		return TJ_SHAPE_REPEAT;
	if (b->instruction_count == 1 && b->repeat_resume && !(b->iflags[0] & IF_REPEAT))
		return TJ_SHAPE_REPEAT;
	return TJ_SHAPE_NONE;
}
static bool tj_block_shape(const iblock_t *b, bool *repeat_block) {
	int k = tj_block_kind(b);
	*repeat_block = k == TJ_SHAPE_REPEAT;
	return k != TJ_SHAPE_NONE;
}

/* delayed transfers (first instruction of a TRANSFER block): the target is taken before the instruction runs */
static uint32_t tj_transfer_target_value;
static void tj_transfer_begin(teak_tcg_core_t *core, const teak_insn_t *in) {
	ix_t x = { .core = core, .s = &core->state, .pc = in->address, .cycle = 0, .access = 0 };
	core->state.pc = in->address;
	tj_transfer_target_value = delayed_transfer_target(&x, in);
	exec_insn(&x, in);
}
static void tj_transfer_end(teak_tcg_core_t *core, uint32_t interrupt) {
	core->state.pc = tj_transfer_target_value;
	if (interrupt)
		interrupt_return_state(&core->state, tj_transfer_target_value);
	core->state.exit_reason = TEAK_EXIT_BRANCH;
}

static void tj_emit_ends_block_repeat(void) {
	tj_dpi(DP_MOV, 0, R12, 0, 1);
	tj_strb(R12, RCORE, TJ_S(block_repeat_end_reached));
}

/* emit one instruction, returns true if it was native */
static bool tj_emit(tj_ctx_t *c, uint32_t i, uint32_t live) {
	unsigned f = c->fallbacks;
	tj_emit_one(c, c->blk->instructions[i], i, live);
	return c->fallbacks == f;
}

typedef struct tj_sites_t {
	uint32_t *site[8];
	uint8_t why[8];	/* chain stop reason (statistics): TJ_STOP_* */
	unsigned n;
} tj_sites_t;
enum { TJ_STOP_REQUEST, TJ_STOP_INTERRUPT, TJ_STOP_BUDGET, TJ_STOP_KEY, TJ_STOP_DYN, TJ_STOP_STATIC, TJ_STOP_GUARD,
	TJ_STOP_N };
static uint32_t tj_last_stop;	/* the reason of the last chain stop (written by the stop stubs) */
uint64_t tj_stop_at[TJ_STOP_N];	/* chain stops by site: request, interrupt, budget, key change, dynamic link miss, static
				 * link miss, chain entry guard */
static void tj_site(tj_sites_t *t, uint32_t *site, int why) {
	t->why[t->n] = (uint8_t) why;
	t->site[t->n++] = site;
}

/* block_epilogue + the slice loop checks of teak_tcg_execute_slice, then a jump through a link into the next
 * block's chain entry; anything unusual -> return 2 (epilogue done) and the C loop takes over */
/* jump through the link in rl if it is linked and was linked under the current program context; else falls through */
/* keyed: lr holds the current key (lp | bcn << 8 | repeat_active << 16 | fetch_split_pending << 24) */
static void tj_emit_link_jump(int rl, bool keyed) {
	uint32_t *miss, *miss2 = NULL, *miss3 = NULL, *miss4 = NULL, *nolp = NULL;
	tj_ldr(R0, rl, (int) offsetof(tj_link_t, ctx));
	tj_ldr(R1, RCORE, TJ_OFF(program_context));
	tj_dpr(DP_CMP, 1, 0, R0, R1);
	tj_dpi_c(C_NE, DP_CMN, 1, 0, R0, 1);	/* TJ_CTX_ANY (0xFFFFFFFF): a successor that does not depend on the bank */
	miss = tj_b_c(C_NE, NULL);
	if (keyed) {
		tj_ldr(R0, rl, (int) offsetof(tj_link_t, key));
		tj_dpr(DP_CMP, 1, 0, R0, RLR);
		miss2 = tj_b_c(C_NE, NULL);
		tj_ldr(R0, rl, (int) offsetof(tj_link_t, endoff));
		tj_dpi(DP_CMP, 1, 0, R0, 0);
		nolp = tj_b_c(C_EQ, NULL);
		tj_ldr_rs(R1, RCORE, R0, 0);	/* block_repeat_end[slot] */
		tj_dpi(DP_SUB, 0, R0, R0, (uint32_t) (TJ_S(block_repeat_end) - TJ_S(block_repeat_start)));
		tj_ldr_rs(R0, RCORE, R0, 0);	/* block_repeat_start[slot] */
		tj_ldr(R12, rl, (int) offsetof(tj_link_t, kend));
		tj_dpr(DP_CMP, 1, 0, R1, R12);
		miss3 = tj_b_c(C_NE, NULL);
		tj_ldr(R12, rl, (int) offsetof(tj_link_t, kstart));
		tj_dpr(DP_CMP, 1, 0, R0, R12);
		miss4 = tj_b_c(C_NE, NULL);
		tj_patch(nolp, tjb.p);
	}
	tj_ldr(R0, rl, (int) offsetof(tj_link_t, code));
	tj_dpi(DP_CMP, 1, 0, R0, 0);
	tj_w(tj_cc(C_NE) | 0x012FFF10U | R0);	/* bxne r0 */
	tj_patch(miss, tjb.p);
	if (keyed) {
		tj_patch(miss2, tjb.p);
		tj_patch(miss3, tjb.p);
		tj_patch(miss4, tjb.p);
	}
}

/* end of a block that closes a block-repeat iteration: block_epilogue's part for it */
static void tj_brep_end(teak_tcg_core_t *core) {
	core->state.block_repeat_end_reached = 0;
	complete_block_repeat(&core->state);
}

static inline uint32_t tj_ctx_key(uint32_t pc, uint32_t ctx);
static void tj_emit_chain_tail(tj_ctx_t *c, const uint32_t *succ, unsigned nsucc, tj_sites_t *ret2,
	const tj_entry_t *e, bool key_may_change, const uint32_t *self_body, int const_cycles
) {
	uint32_t *skip;

	(void) c;
	if (nsucc == 0) {	/* computed pc: block_epilogue's pc &= 0xFFFF */
		tj_ldr(R0, RCORE, TJ_S(pc));
		tj_uxth(R0, R0);
		tj_str(R0, RCORE, TJ_S(pc));
	}
	/* block_epilogue: last_block_cycles += batch_block_cycles + wait_cycles, wait_cycles = 0 (jit_entries, a debug
	 * counter, is not kept for chained blocks) */
	tj_ldr(R1, RCORE, TJ_OFF(wait_cycles));
	tj_ldr(R2, RCORE, TJ_OFF(last_block_cycles));
	if (const_cycles > 0) {	/* a simple block: batch_block_cycles is its instruction count (tj_exec, chain entry) */
		tj_addi(R2, R2, const_cycles);
	} else {
		tj_ldr(R0, RCORE, TJ_OFF(batch_block_cycles));
		tj_dpr(DP_ADD, 0, R2, R2, R0);
	}
	tj_dpr(DP_ADD, 0, R2, R2, R1);
	tj_str(R2, RCORE, TJ_OFF(last_block_cycles));
	tj_dpi(DP_MOV, 0, R1, 0, 0);
	tj_str(R1, RCORE, TJ_OFF(wait_cycles));
	if (c->blk->ends_block_repeat) {
		/* complete_block_repeat inline for this block's key (lp = 1, bcn, start, end known); else the C helper */
		uint8_t slot = teak_block_repeat_slot(e->bcn);
		uint32_t start = c->core->state.block_repeat_start[slot] & 0xFFFFU, end = c->core->state.block_repeat_end[slot];
		uint32_t *generic, *done1, *done2, *done3, *pop, *pop2 = NULL;
		tj_ldrh(R0, RCORE, TJ_S(lp));
		tj_mov32(R1, 1U | (uint32_t) e->bcn << 8);
		tj_dpr(DP_CMP, 1, 0, R0, R1);
		generic = tj_b_c(C_NE, NULL);
		tj_dpi(DP_MOV, 0, R0, 0, 0);
		tj_strb(R0, RCORE, TJ_S(block_repeat_end_reached));
		tj_ldr(R0, RCORE, TJ_S(pc));
		tj_mov32(R1, (end + 1) & 0xFFFFU);
		tj_dpr(DP_CMP, 1, 0, R0, R1);
		done1 = tj_b_c(C_NE, NULL);
		tj_ldrh(R0, RCORE, TJ_S(block_repeat_lc) + 2 * slot);
		tj_dpi(DP_CMP, 1, 0, R0, 0);
		pop = tj_b_c(C_EQ, NULL);
		tj_dpi(DP_SUB, 0, R0, R0, 1);
		tj_strh(R0, RCORE, TJ_S(block_repeat_lc) + 2 * slot);
		if (start == (end & 0xFFFFU)) {
			tj_dpi(DP_CMP, 1, 0, R0, 0);
			pop2 = tj_b_c(C_EQ, NULL);
		}
		tj_mov32(R0, start);
		tj_str(R0, RCORE, TJ_S(pc));
		done2 = tj_b_c(C_AL, NULL);
		tj_patch(pop, tjb.p);
		if (pop2 != NULL)
			tj_patch(pop2, tjb.p);
		tj_dpi(DP_MOV, 0, R0, 0, (uint32_t) ((e->bcn - 1) & TEAK_BLOCK_REPEAT_COUNTER_MASK));
		tj_strb(R0, RCORE, TJ_S(bcn));
		tj_dpi(DP_MOV, 0, R0, 0, ((e->bcn - 1) & TEAK_BLOCK_REPEAT_COUNTER_MASK) != 0);
		tj_strb(R0, RCORE, TJ_S(lp));
		done3 = tj_b_c(C_AL, NULL);
		tj_patch(generic, tjb.p);
		tj_mov(R0, RCORE);
		tj_call((const void *) tj_brep_end);
		tj_patch(done1, tjb.p);
		tj_patch(done2, tjb.p);
		tj_patch(done3, tjb.p);
		tj_ldr(R2, RCORE, TJ_OFF(last_block_cycles));
	}
	/* slice loop: exit / interrupt requests, a serviceable interrupt, the cycle budget */
	_Static_assert(offsetof(teak_state_t, exit_request) == offsetof(teak_state_t, interrupt_request) + 4 &&
		offsetof(teak_state_t, interrupt_lines) == offsetof(teak_state_t, pending_interrupts) + 4 &&
		offsetof(teak_state_t, interrupt_request) % 4 == 0 && offsetof(teak_state_t, pending_interrupts) % 4 == 0,
		"ldrd pairs");
	tj_ldrd(R0, RCORE, TJ_S(interrupt_request));	/* r0 interrupt_request, r1 exit_request */
	tj_dpr(DP_ORR, 1, R0, R0, R1);
	tj_site(ret2, tj_b_c(C_NE, NULL), TJ_STOP_REQUEST);
	tj_ldrd(R0, RCORE, TJ_S(pending_interrupts));	/* r0 pending_interrupts, r1 interrupt_lines */
	tj_dpr(DP_ORR, 1, R0, R0, R1);
	skip = tj_b_c(C_EQ, NULL);
	tj_dpi(DP_TST, 1, 0, R0, 8);	/* NMI */
	tj_site(ret2, tj_b_c(C_NE, NULL), TJ_STOP_INTERRUPT);
	tj_ldrb(R1, RCORE, TJ_S(ie));
	tj_dpi(DP_CMP, 1, 0, R1, 0);
	tj_ldst_c(C_NE, true, true, R1, RCORE, TJ_S(interrupt_mask));
	tj_dpr_c(C_NE, DP_AND, 0, R0, R0, R1, SH_LSL, 0);
	tj_dpi_c(C_NE, DP_TST, 1, 0, R0, 7);
	tj_site(ret2, tj_b_c(C_NE, NULL), TJ_STOP_INTERRUPT);
	tj_patch(skip, tjb.p);
	tj_ldr(R1, RCORE, TJ_OFF(chain_cycle_limit));
	tj_dpr(DP_CMP, 1, 0, R2, R1);
	tj_site(ret2, tj_b_c(C_HS, NULL), TJ_STOP_BUDGET);
	{	/* the C slice loop's exit_reason = NONE: only a branch, a transfer or a C-run instruction sets another */
		const iblock_t *bb = c->blk;
		const teak_insn_t *last = bb->instructions[bb->instruction_count - 1];
		if (c->fallbacks != 0 || tj_block_kind(bb) != TJ_SHAPE_SIMPLE || tj_is_branch(last)) {
			tj_dpi(DP_MOV, 0, R0, 0, TEAK_EXIT_NONE);
			tj_str(R0, RCORE, TJ_S(exit_reason));
		}
	}
	/* the block-repeat state must still be this block's key (then start/end are too: only bkrep, which ends a
	 * block, changes them), no repeat, no fetch split: the successors' keys are then this block's key */
	if (key_may_change) {	/* only C-run instructions (and a block-repeat end) can change it */
		tj_ldrh(R0, RCORE, TJ_S(lp));	/* lp | bcn << 8 */
		tj_ldrb(R1, RCORE, TJ_S(repeat_active));
		tj_dpr_c(C_AL, DP_ORR, 0, R0, R0, R1, SH_LSL, 16);
		tj_ldrb(R1, RCORE, TJ_S(fetch_split_pending));
		tj_dpr_c(C_AL, DP_ORR, 0, R0, R0, R1, SH_LSL, 24);
		/* el71-native: no stop on a changed key: keyed links (the key stays in lr; a fetch split or an active repeat
		 * never matches a link key) */
		tj_mov(RLR, R0);
		(void) TJ_STOP_KEY;
	}
	if (nsucc == 0) {	/* dynamic successor (return): TJ_DYN links that remember the last targets (el71-native: 4) */
		tj_link_t *l = &tj_links[tj_nlinks];
		tj_nlinks += TJ_DYN;
		memset(l, 0, TJ_DYN * sizeof(*l));
		for (unsigned k = 0; k < TJ_DYN; k++) {
			l[k].dynamic = k == 0 ? 1 : 0x100;	/* head: 1 + next slot to replace */
			l[k].pc = 0xFFFFFFFFU;
			l[k].owner = (tj_entry_t *) e;
		}
		_Static_assert(sizeof(tj_link_t) == 48, "dynamic link indexing");
		tj_mov32(R3, (uint32_t) (uintptr_t) l);
		tj_ldr(R0, RCORE, TJ_S(pc));
		tj_dpr_c(C_AL, DP_EOR, 0, R1, R0, R0, SH_LSR, 5);
		tj_dpr_c(C_AL, DP_EOR, 0, R1, R1, R0, SH_LSR, 10);
		tj_dpi(DP_AND, 0, R1, R1, TJ_DYN - TJ_DYN_WAYS);
		tj_dpr_c(C_AL, DP_ADD, 0, R1, R1, R1, SH_LSL, 1);	/* x 3 */
		tj_dpr_c(C_AL, DP_ADD, 0, R2, R3, R1, SH_LSL, 4);	/* x 16: the group */
		for (int way = 0; way < TJ_DYN_WAYS; way++) {	/* return sites / contexts sharing the group */
			tj_ldr(R0, RCORE, TJ_S(pc));
			tj_ldr(R1, R2, (int) (way * sizeof(tj_link_t) + offsetof(tj_link_t, pc)));
			tj_dpr(DP_CMP, 1, 0, R0, R1);
			uint32_t *miss1 = tj_b_c(C_NE, NULL);
			tj_addi(R3, R2, (int32_t) (way * sizeof(tj_link_t)));
			tj_emit_link_jump(R3, key_may_change);
			tj_patch(miss1, tjb.p);
		}
		tj_mov32(R3, (uint32_t) (uintptr_t) l);
		tj_mov32(R12, (uint32_t) (uintptr_t) &tj_want_link);
		tj_str(R3, R12, 0);
		tj_site(ret2, tj_b_c(C_AL, NULL), TJ_STOP_DYN);
		return;
	}
	for (unsigned k = 0; k < nsucc; k++) {
		tj_link_t *l = &tj_links[tj_nlinks];
		uint32_t *other = NULL;
		tj_nlinks += TJ_SCTX;
		memset(l, 0, TJ_SCTX * sizeof(*l));
		for (unsigned j = 0; j < TJ_SCTX; j++) {
			l[j].pc = succ[k];
			l[j].owner = (tj_entry_t *) e;
		}
		l->slots = TJ_SCTX;
		if (k + 1 < nsucc) {
			tj_ldr(R0, RCORE, TJ_S(pc));
			tj_mov32(R1, succ[k]);
			tj_dpr(DP_CMP, 1, 0, R0, R1);
			other = tj_b_c(C_NE, NULL);
		}
		if (succ[k] == e->pc && self_body != NULL) {
			/* loop back into this block: same key, same mode fields (the block changes none); only the program
			 * context must still be the translation's */
			uint32_t *skip_self = NULL;
			if (key_may_change) {
				tj_mov32(R1, (uint32_t) e->lp | (uint32_t) e->bcn << 8);
				tj_dpr(DP_CMP, 1, 0, RLR, R1);
				skip_self = tj_b_c(C_NE, NULL);
			}
			if (tj_ctx_key(e->pc, c->core->program_context) & 0x80000000U) {	/* fixed ROM: any context */
				tj_b_c(C_AL, self_body);
			} else {
				tj_ldr(R0, RCORE, TJ_OFF(program_context));
				tj_mov32(R1, c->core->program_context);
				tj_dpr(DP_CMP, 1, 0, R0, R1);
				tj_b_c(C_EQ, self_body);
			}
			if (skip_self != NULL)
				tj_patch(skip_self, tjb.p);
		}
		tj_mov32(R3, (uint32_t) (uintptr_t) l);
		tj_emit_link_jump(R3, key_may_change);
		for (unsigned j = 1; j < TJ_SCTX; j++) {
			tj_addi(R2, R3, (int32_t) (j * sizeof(tj_link_t)));
			tj_emit_link_jump(R2, key_may_change);
		}
		tj_mov32(R12, (uint32_t) (uintptr_t) &tj_want_link);
		tj_str(R3, R12, 0);
		tj_site(ret2, tj_b_c(C_AL, NULL), TJ_STOP_STATIC);
		if (other != NULL)
			tj_patch(other, tjb.p);
	}
}

static tj_fn_t tj_compile(teak_tcg_core_t *core, tj_entry_t *e, bool diff) {
	iblock_t *b = &e->blk;
	tj_ctx_t *c = &tj_c;
	uint32_t n = b->instruction_count;
	uint32_t live_after[TEAK_TCG_MAX_BLOCK_INSTRUCTIONS];
	uint32_t live = FALL;
	uint32_t *start, *guard, *ret, *bail, *ret2, *body, *chain = NULL;
	uint32_t succ[3];
	unsigned nsucc = 0;
	tj_sites_t ret2_sites = { .n = 0 };
	bool repeat_block;
	int kind = tj_block_kind(b);
	/* [rep #imm, X] with a native X: chainable both ways (el71-native) */
	bool rep_chain = kind == TJ_SHAPE_REPEAT && n == 2 && !b->repeat_resume && !e->repeat &&
		b->instructions[0]->opcode == TEAK_OP_REPEAT_IMMEDIATE;
	uint32_t rep_cycles = rep_chain ? 2U + b->instructions[0]->immediate : 0;

	if (!tj_block_shape(b, &repeat_block))
		return NULL;
	memset(c, 0, sizeof(*c));
	c->core = core;
	c->blk = b;
	c->n = n;
	c->diff = diff;
	c->flat = tj_flat_on && core->jit_flat != 0;
	c->ps = core->state.product_shift <= 3 ? core->state.product_shift : -1;
	c->ps_entry = true;
	c->mode_known = true;
	c->guards = 0;

	for (int i = (int) n - 1; i >= 0; i--) {
		uint32_t r, w;
		if (repeat_block || ((b->iflags[i] & IF_WRITE) && i != (int) n - 1 && kind == TJ_SHAPE_SIMPLE))
			live = FALL;
		live_after[i] = live;
		tj_flag_effects(b->instructions[i], &r, &w);
		live = (live & ~w) | r;
	}

	tjb.start = tjb.p = tj_code + tj_code_used;
	tjb.end = tj_code + TJ_CODE_BYTES / 4;
	tjb.overflow = false;
	start = tjb.p;
	tjrc.on = false;
	tjrc.n = 0;
	tjrc.stub_open = false;
	tjrc.base = RCORE;
	tj_pf_kill();

	tj_push(0x4FF8);	/* r3-r11, lr (8-byte aligned stack for the helper calls) */
	tj_mov(RCORE, R0);
	tj_addi(RRD, RCORE, TJ_OFF(data_map.jit_read));
	tj_ldr(RFLAT, RCORE, TJ_OFF(jit_flat));
	guard = tj_b_c(C_AL, NULL);	/* -> entry guards (emitted at the end) -> body */
	body = tjb.p;
	tjrc.on = tj_rc_enabled && !repeat_block;	/* register cache over the straight-line body */

	if (kind == TJ_SHAPE_TRANSFER) {
		const teak_insn_t *t = b->instructions[0];
		bool native_retd = t->opcode == TEAK_OP_DELAYED_RETURN;
		if (native_retd) {
			/* retd: target = pop_pc(0) now (the instruction itself does nothing), kept in core->chain_exit_pc */
			c->in = t;
			c->i = 0;
			c->access = 0;
			tj_ldrh(R0, RCORE, TJ_S(sp));
			tj_dread(c, R1, R0, TEAK_DATA_SPACE_ALL);
			tj_dpi(DP_ADD, 0, R0, R0, 1);
			tj_uxth(R0, R0);
			tj_ldrb(R7, RCORE, TJ_S(cpc));
			tj_dpi(DP_CMP, 1, 0, R7, 0);
			uint32_t *skip2 = tj_b_c(C_NE, NULL);
			tj_dread(c, R2, R0, TEAK_DATA_SPACE_ALL);
			tj_dpi(DP_ADD, 0, R0, R0, 1);
			tj_uxth(R0, R0);
			tj_dpr_c(C_AL, DP_ORR, 0, R1, R2, R1, SH_LSL, 16);
			tj_patch(skip2, tjb.p);
			tj_strh(R0, RCORE, TJ_S(sp));
			tj_str(R1, RCORE, TJ_OFF(chain_exit_pc));
		} else {
			tj_mov(R0, RCORE);
			tj_mov32(R1, (uint32_t) (uintptr_t) t);
			tj_call((const void *) tj_transfer_begin);
		}
		if (tj_may_write_ps(t)) {
			c->ps = -1;
			c->ps_entry = false;
		}
		if (tj_may_write_mode(t))
			c->mode_known = false;
		for (uint32_t i = 1; i < n; i++)
			tj_emit(c, i, live_after[i]);
		if (b->ends_block_repeat)
			tj_emit_ends_block_repeat();
		if (native_retd) {
			tj_ldr(R0, RCORE, TJ_OFF(chain_exit_pc));
			tj_str(R0, RCORE, TJ_S(pc));
			tj_dpi(DP_MOV, 0, R0, 0, TEAK_EXIT_BRANCH);
			tj_str(R0, RCORE, TJ_S(exit_reason));
		} else {
			tj_mov(R0, RCORE);
			tj_dpi(DP_MOV, 0, R1, 0, t->opcode == TEAK_OP_DELAYED_RETURN_INTERRUPT);
			tj_call((const void *) tj_transfer_end);
		}
	} else if (!repeat_block) {
		for (uint32_t i = 0; i < n; i++) {
			const teak_insn_t *in = b->instructions[i];
			bool native = tj_emit(c, i, live_after[i]);
			if (i + 1 == n) {
				if (b->ends_block_repeat)
					tj_emit_ends_block_repeat();
				if (native && !tj_is_branch(in))
					tj_set_pc_c(C_AL, insn_end(in), -1);
				/* successors known at translation time (for chaining) */
				if (native && tj_is_branch(in)) {
					if (in->opcode != TEAK_OP_RETURN && in->opcode != TEAK_OP_CALL_ACCUMULATOR) {
						succ[nsucc++] = in->branch_target & 0xFFFFU;
						if (in->condition != TEAK_COND_TRUE)
							succ[nsucc++] = insn_end(in);
					}
				} else if (native || !tcg_is_loop_control(in)) {
					succ[nsucc++] = insn_end(in);
				}
			} else if (b->iflags[i] & IF_WRITE) {
				if (diff) {
					tj_mov(R0, RCORE);
					tj_call((const void *) tj_check_requests);
					tj_dpi(DP_CMP, 1, 0, R0, 0);
				} else {	/* only a C slow path can have raised a request (others: noticed at the block end) */
					tj_ldr(R12, RCORE, TJ_OFF(jit_wexit));
					tj_dpi(DP_CMP, 1, 0, R12, 0);
				}
				if (tj_xs_on && tjrc.on && !tjrc.stub_open) {
					/* the deferred stores go to the (rarely taken) exit stub: the cache stays dirty here */
					tj_exit_t *x = &c->exits[c->nexits];
					x->ndirty = 0;
					for (unsigned k = 0; k < tjrc.n; k++)
						if (tjrc.e[k].dirty)
							x->dirty[x->ndirty++] = tjrc.e[k];
					x->site = tj_b_raw(C_NE, NULL);
				} else {
					c->exits[c->nexits].ndirty = 0;
					c->exits[c->nexits].site = tj_b_c(C_NE, NULL);
				}
				c->exits[c->nexits].next_pc = insn_end(in);
				c->exits[c->nexits].adjust = n - 1 - i;
				c->nexits++;
			}
		}
	} else if (tj_rep_store_plan(c, b)) {
		/* rep; mov REG, (rn)+-: a fill loop with the value, the address and repc in host registers */
		uint32_t xi = n - 1;
		const teak_insn_t *x = b->instructions[xi];
		int32_t step = tj_c.rep_step;
		uint32_t *loop, *done, *stop;
		if (n == 2)
			tj_emit(c, 0, FALL);
		c->in = x;
		c->i = xi;
		c->access = 0;
		tj_y_reg = -1;
		tj_rep_store_value(c, x->register_code);	/* -> r1 */
		tj_ldrh(R0, RCORE, tj_r_off(x->address_register));
		tj_ldrh(R2, RCORE, TJ_S(repc));
		tj_ldr(R3, RCORE, TJ_OFF(repeat_stop_repc));
		bool page_cached = !tj_c.rep_modulo && (step == 1 || step == -1) && !c->diff && c->nslow < ARRAY_SIZE(c->slow);
		uint32_t *reload_site = NULL, *cont = NULL;
		if (page_cached) {	/* the write page is looked up again only when the address leaves it */
			tj_dpr_c(C_AL, DP_MOV, 0, R12, 0, R0, SH_LSR, 8);
			tj_wtab(R12, R12);
			tj_dpr_c(C_AL, DP_MOV, 0, R8, 0, R0, SH_LSL, 1);	/* biased page + 2 * address */
		}
		loop = tjb.p;
		c->access = 0;
		if (page_cached) {
			tj_slow_t *sl = &c->slow[c->nslow++];
			sl->kind = SLOW_WRITE;
			sl->ra = R0;
			sl->rv = R1;
			sl->packed = tj_packed(c);
			tj_dpi(DP_CMP, 1, 0, R12, 0);
			sl->site = tj_b_c(C_EQ, NULL);
			tj_ldsthr(false, 0xB, R1, R12, R8);	/* strh r1, [r12, r8] */
			sl->resume = tjb.p;
			c->access++;
			tj_addi(R0, R0, step);
			tj_uxth(R0, R0);
			if (step == 1) {
				tj_dpi(DP_ADD, 0, R8, R8, 2);
				tj_dpi(DP_TST, 1, 0, R0, 0xFF);
			} else {
				tj_dpi(DP_SUB, 0, R8, R8, 2);
				tj_dpi(DP_AND, 0, R7, R0, 0xFF);
				tj_dpi(DP_CMP, 1, 0, R7, 0xFF);
			}
			reload_site = tj_b_c(C_EQ, NULL);
			cont = tjb.p;
		} else {
			tj_dwrite(c, R0, R1, R8);
		}
		if (page_cached) {
		} else if (tj_c.rep_modulo) {
			const teak_modulo_step_t *m = &tj_c.rep_mod;
			int k = 32 - __builtin_clz(m->mask);
			bool wraps = m->boundary <= m->mask;
			if (wraps && tj_imm(m->boundary) < 0)
				tj_mov32(R12, m->boundary);
			tj_ubfx(RLR, R0, 0, k);
			if (wraps) {
				if (tj_imm(m->boundary) >= 0)
					tj_dpi(DP_CMP, 1, 0, RLR, m->boundary);
				else
					tj_dpr(DP_CMP, 1, 0, RLR, R12);
			}
			tj_addi(RLR, RLR, step);
			tj_ubfx(RLR, RLR, 0, k);
			if (wraps)
				tj_mov32_c(C_EQ, RLR, m->wrap_target);
			tj_bfi(R0, RLR, 0, k);
		} else if (step != 0) {
			tj_addi(R0, R0, step);
			tj_uxth(R0, R0);
		}
		if (page_cached)
			cont = tjb.p;
		tj_dpi(DP_CMP, 1, 0, R2, 0);
		done = tj_b_c(C_EQ, NULL);
		tj_dpi(DP_SUB, 0, R2, R2, 1);
		tj_dpr(DP_CMP, 1, 0, R2, R3);
		tj_b_c(C_HS, loop);
		uint32_t *past_reload = NULL;
		if (page_cached) {	/* out of line: the next write page */
			past_reload = tj_b_c(C_AL, NULL);
			tj_patch(reload_site, tjb.p);
			tj_dpr_c(C_AL, DP_MOV, 0, R12, 0, R0, SH_LSR, 8);
			tj_wtab(R12, R12);
			tj_dpr_c(C_AL, DP_MOV, 0, R8, 0, R0, SH_LSL, 1);
			tj_b_c(C_AL, cont);
			tj_patch(past_reload, tjb.p);
		}
		stop = tjb.p;	/* repc < stop: batch_block_cycles -= repc + 1; pc = x */
		(void) stop;
		tj_strh(R0, RCORE, tj_r_off(x->address_register));
		tj_strh(R2, RCORE, TJ_S(repc));
		tj_dpi(DP_ADD, 0, R12, R2, 1);
		tj_ldr(RLR, RCORE, TJ_OFF(batch_block_cycles));
		tj_dpr(DP_SUB, 0, RLR, RLR, R12);
		tj_str(RLR, RCORE, TJ_OFF(batch_block_cycles));
		tj_mov32(R12, x->address);
		tj_str(R12, RCORE, TJ_S(pc));
		c->ret_sites[c->nret++] = tj_b_c(C_AL, NULL);
		tj_patch(done, tjb.p);
		tj_strh(R0, RCORE, tj_r_off(x->address_register));
		tj_strh(R2, RCORE, TJ_S(repc));
		tj_dpi(DP_MOV, 0, R12, 0, 0);
		tj_strb(R12, RCORE, TJ_S(repeat_active));
		tj_set_pc_c(C_AL, insn_end(x), -1);
		if (rep_chain)
			succ[nsucc++] = insn_end(x);
	} else {
		uint32_t xi = n - 1;
		const teak_insn_t *x = b->instructions[xi];
		uint32_t *loop, *done, *stop;
		bool native;
		if (n == 2)
			tj_emit(c, 0, FALL);
		native = tj_emit(c, xi, FALL);
		if (b->ends_block_repeat)
			tj_emit_ends_block_repeat();
		loop = tjb.p;
		tj_ldrh(R12, RCORE, TJ_S(repc));
		tj_dpi(DP_CMP, 1, 0, R12, 0);
		done = tj_b_c(C_EQ, NULL);
		tj_dpi(DP_SUB, 0, R12, R12, 1);
		tj_strh(R12, RCORE, TJ_S(repc));
		tj_ldr(RLR, RCORE, TJ_OFF(repeat_stop_repc));
		tj_dpr(DP_CMP, 1, 0, R12, RLR);
		stop = tj_b_c(C_LO, NULL);
		tj_emit(c, xi, FALL);
		if (b->ends_block_repeat)
			tj_emit_ends_block_repeat();
		tj_b_c(C_AL, loop);
		/* stop: batch_block_cycles -= repc + 1; pc = x */
		tj_patch(stop, tjb.p);
		tj_dpi(DP_ADD, 0, R12, R12, 1);
		tj_ldr(RLR, RCORE, TJ_OFF(batch_block_cycles));
		tj_dpr(DP_SUB, 0, RLR, RLR, R12);
		tj_str(RLR, RCORE, TJ_OFF(batch_block_cycles));
		tj_mov32(R12, x->address);
		tj_str(R12, RCORE, TJ_S(pc));
		c->ret_sites[c->nret++] = tj_b_c(C_AL, NULL);
		tj_patch(done, tjb.p);
		tj_dpi(DP_MOV, 0, R12, 0, 0);
		tj_strb(R12, RCORE, TJ_S(repeat_active));
		if (native)
			tj_set_pc_c(C_AL, insn_end(x), -1);
		if (rep_chain && native)
			succ[nsucc++] = insn_end(x);
		else
			rep_chain = false;
	}
	tj_rc_reset();	/* write back at the end of the body */
	tjrc.on = false;
	uint32_t *body_end = tjb.p;
	if (tjrc.stub_open)
		tjb.overflow = true;
	if (b->ends_block_repeat && nsucc == 1 && !e->repeat) {	/* the iteration may loop back */
		uint8_t slot = teak_block_repeat_slot(e->bcn);
		if (e->lp && succ[0] == ((core->state.block_repeat_end[slot] + 1) & 0xFFFFU))
			succ[nsucc++] = core->state.block_repeat_start[slot] & 0xFFFFU;
		else
			nsucc = 0;
	}
	bool dynamic = !b->ends_block_repeat && nsucc == 0 && (kind == TJ_SHAPE_TRANSFER || kind == TJ_SHAPE_SIMPLE);
	if (tj_chain_on && !diff && (kind == TJ_SHAPE_SIMPLE || dynamic || rep_chain) && (nsucc > 0 || dynamic) &&
		tj_nlinks + nsucc * TJ_SCTX + TJ_DYN <= TJ_MAX_LINKS)
		tj_emit_chain_tail(c, succ, nsucc, &ret2_sites, e, c->fallbacks != 0 || b->ends_block_repeat ||
			(kind == TJ_SHAPE_TRANSFER && b->instructions[0]->opcode != TEAK_OP_DELAYED_RETURN) || rep_chain,
			kind == TJ_SHAPE_SIMPLE && c->mode_known && c->ps_entry ? body : NULL, rep_chain ? 0 : (int) n);
	if (kind == TJ_SHAPE_SIMPLE || kind == TJ_SHAPE_TRANSFER) {	/* chained in: the C epilogue reads it */
		tj_mov32(R12, n);
		tj_str(R12, RCORE, TJ_OFF(batch_block_cycles));
	}
	ret = tjb.p;
	tj_dpi(DP_MOV, 0, R0, 0, 0);
	tj_pop(0x8FF8);
	for (unsigned k = 0; k < c->nret; k++)
		tj_patch(c->ret_sites[k], ret);
	for (unsigned k = 0; k < c->nexits; k++) {	/* (simple blocks only) */
		tj_patch(c->exits[k].site, tjb.p);
		for (unsigned d = 0; d < c->exits[k].ndirty; d++)
			tj_rc_raw_store(&c->exits[k].dirty[d]);
		tj_dpi(DP_MOV, 0, R12, 0, 0);
		tj_str(R12, RCORE, TJ_OFF(jit_wexit));
		tj_mov32(R12, c->exits[k].next_pc);
		tj_str(R12, RCORE, TJ_S(pc));
		tj_mov32(R12, n - c->exits[k].adjust);
		tj_str(R12, RCORE, TJ_OFF(batch_block_cycles));
		tj_b_c(C_AL, ret);
	}
	bail = tjb.p;
	tj_dpi(DP_MOV, 0, R0, 0, 1);
	tj_pop(0x8FF8);
	ret2 = tjb.p;
	tj_dpi(DP_MOV, 0, R0, 0, 2);	/* the chain tail did the block epilogue */
	tj_pop(0x8FF8);
	for (unsigned k = 0; k < ret2_sites.n; k++) {	/* via a stub that notes the reason */
		tj_patch(ret2_sites.site[k], tjb.p);
		tj_dpi(DP_MOV, 0, R1, 0, ret2_sites.why[k]);
		tj_mov32(R12, (uint32_t) (uintptr_t) &tj_last_stop);
		tj_str(R1, R12, 0);
		tj_b_c(C_AL, ret2);
	}
	tj_emit_stubs(c);
	/* chain entry: batch setup of execute_block for a simple block, product shift check, then the body */
	if (tj_chain_on && !diff && (kind == TJ_SHAPE_SIMPLE || kind == TJ_SHAPE_TRANSFER || rep_chain)) {
		/* batch_iterations and repeat_stop_repc are 0 for simple blocks already; batch_cycles_remaining is
		 * never read (wait states only decrement it) */
		chain = tjb.p;
		if (rep_chain) {
			/* the whole repeat must fit the cycle budget (then repeat_stop_repc is 0), else the C loop runs it */
			uint32_t *short_budget;
			tj_ldr(R0, RCORE, TJ_OFF(chain_cycle_limit));
			tj_ldr(R1, RCORE, TJ_OFF(last_block_cycles));
			tj_dpr(DP_SUB, 0, R0, R0, R1);
			tj_mov32(R1, rep_cycles);
			tj_dpr(DP_CMP, 1, 0, R0, R1);
			short_budget = tj_b_c(C_LO, NULL);
			tj_str(R1, RCORE, TJ_OFF(batch_block_cycles));
			tj_dpi(DP_MOV, 0, R1, 0, 0);
			tj_str(R1, RCORE, TJ_OFF(repeat_stop_repc));
			uint32_t *over = tj_b_c(C_AL, NULL);
			tj_patch(short_budget, tjb.p);
			tj_dpi(DP_MOV, 0, R1, 0, TJ_STOP_BUDGET);
			tj_mov32(R12, (uint32_t) (uintptr_t) &tj_last_stop);
			tj_str(R1, R12, 0);
			tj_b_c(C_AL, ret2);
			tj_patch(over, tjb.p);
		}
		/* simple / transfer blocks: batch_block_cycles is set where it is read (exits, return to C, tj_exec) */
		uint32_t *gfail = NULL;
		if (c->guards != 0) {
			uint32_t *over = tj_b_c(C_AL, NULL);
			gfail = tjb.p;
			tj_dpi(DP_MOV, 0, R1, 0, TJ_STOP_GUARD);
			tj_mov32(R12, (uint32_t) (uintptr_t) &tj_last_stop);
			tj_str(R1, R12, 0);
			tj_b_c(C_AL, ret2);
			tj_patch(over, tjb.p);
		}
		tj_emit_guards(c, &core->state, gfail);
		tj_b_c(C_AL, body);
	}
	tj_patch(guard, tjb.p);
	tj_emit_guards(c, &core->state, bail);
	tj_b_c(C_AL, body);
	if (tjb.overflow)
		return NULL;
	e->ps = c->guards != 0 ? 0 : 0xFF;
	e->chain_entry = chain;
	e->body_entry = chain != NULL && !rep_chain ? body : NULL;
	e->gmask = (uint8_t) c->guards;
	e->keeps_modes = c->mode_known && c->ps_entry && kind == TJ_SHAPE_SIMPLE;
	for (int g = 0; g < TJ_G_COUNT; g++)
		e->gval[g] = (uint16_t) tj_guard_value(&core->state, g);
	if (tj_map_file != NULL) {	/* EL71_DSP_JIT_MAP=PREFIX: PREFIX.map (host address, words, block) + PREFIX.code */
		long off = ftell(tj_code_file);
		fwrite(start, 4, (size_t) (tjb.p - start), tj_code_file);
		fprintf(tj_map_file, "%08x %u %05x %u %u %ld %u %u %u %u\n", (uint32_t) (uintptr_t) start,
			(unsigned) (tjb.p - start), e->pc | (e->ctx & 3) << 16, n, c->fallbacks, off, (unsigned) (body - start),
			(unsigned) (body_end - start), (unsigned) (ret - start), chain ? (unsigned) (chain - start) : 0);
		fflush(tj_map_file);
		fflush(tj_code_file);
	}
	__builtin___clear_cache((char *) start, (char *) tjb.p);
	tj_code_used = (size_t) (tjb.p - tj_code);
	teak_jit_rc_stats[0] = tjrc.fwd;
	teak_jit_rc_stats[1] = tjrc.dead;
	teak_jit_rc_stats[2] = tjrc.flushed;
	teak_jit_rc_stats[3] = tjrc.fails;
	teak_jit_rc_stats[6] = tj_pf_made;
	teak_jit_rc_stats[7] = tj_pf_hits;
	teak_jit_stats[1]++;
	teak_jit_stats[7] += c->fallbacks;
	return (tj_fn_t) (void *) start;
}

/* ---------------------------------------------------------------------------------------------- cache */
static uint32_t tj_rom_base = 0x10000, tj_bank_base = 0x10000, tj_bank_count;

/* the part of program_context a block at pc depends on: mask ROM blocks only on the bank (if banked) */
static inline uint32_t tj_ctx_key(uint32_t pc, uint32_t ctx) {
	if (tj_bank_count == 0)
		return ctx;
	if (pc < tj_rom_base)	/* program RAM: the program generation, not the bank (el71-native) */
		return 0x20000000U | ctx / tj_bank_count;
	if (pc + TEAK_TCG_MAX_BLOCK_INSTRUCTIONS * 2 < tj_bank_base)
		return 0x80000000U;
	return 0x40000000U | ((tj_bank_count & (tj_bank_count - 1)) == 0 ? ctx & (tj_bank_count - 1) : ctx % tj_bank_count);
}

static inline unsigned tj_hash(uint32_t pc, uint32_t ctx, uint32_t end, const teak_state_t *s) {
	uint32_t h = pc ^ ctx * 0x85EBCA77U ^ end * 0xC2B2AE3DU ^ (uint32_t) s->bcn << 20 ^ (uint32_t) s->repeat_active << 23;
	h ^= h >> 16;	/* murmur3 finaliser */
	h *= 0x85EBCA6BU;
	h ^= h >> 13;
	h *= 0xC2B2AE35U;
	h ^= h >> 16;
	return h & (TJ_HASH - 2);	/* even: two-way set {h, h + 1} */
}

/* a translation goes away: cut the links into it, forget it in the front cache (no global unlink) */
static void tj_forget(tj_entry_t *e) {
	if (e == NULL)
		return;
	for (unsigned k = 0; k < tj_nlinks; k++)
		if (tj_links[k].target == e) {
			tj_links[k].code = NULL;
			tj_links[k].target = NULL;
			if (tj_links[k].dynamic)
				tj_links[k].pc = 0xFFFFFFFFU;
		}
	for (unsigned k = 0; k < TJ_L1; k++)
		if (tj_l1[k] == e)
			tj_l1[k] = NULL;
	tj_want_link = NULL;
}
static void tj_drop(unsigned h) {
	tj_forget(tj_tab[h]);
	free(tj_tab[h]);
	tj_tab[h] = NULL;
}

/* decode + translate the block at the current state into e (key fields set); false if not translatable */
static bool tj_fill(teak_tcg_core_t *core, tj_entry_t *e, uint32_t end, uint32_t start, bool diff, bool compile) {
	teak_state_t *s = &core->state;
	bool repeat_block;

	if (!prepare_block(core, &e->blk) || !tj_block_shape(&e->blk, &repeat_block))
		return false;
	for (uint32_t i = 0; i < e->blk.instruction_count; i++) {
		e->insn[i] = *e->blk.instructions[i];
		e->blk.instructions[i] = &e->insn[i];
	}
	e->pc = s->pc;
	e->ctx = tj_ctx_key(s->pc, core->program_context);
	e->repeat = s->repeat_active;
	e->lp = s->lp;
	e->bcn = s->bcn;
	e->end = end;
	e->start = start;
	e->ggen = tj_ggen;
	e->page0 = (uint16_t) ((s->pc & 0xFFFFU) >> 8);
	e->page1 = (uint16_t) (((s->pc + e->blk.words - 1) & 0xFFFFU) >> 8);
	e->gen0 = tj_pgen[e->page0];
	e->gen1 = tj_pgen[e->page1];
	if (!compile)
		return true;
	e->code = tj_compile(core, e, diff);
	return e->code != NULL;
}

/* chain entry of a block a C kernel runs (teak_kernels.h): batch setup, the kernel; rc 1 (pre-check failed) -> the
 * block's translated code, rc 2 (stopped, epilogue done) -> return 2, rc 0 (left the loop) -> a dynamic chain tail */
static void *tj_kernel_entry(teak_tcg_core_t *core, tj_entry_t *e) {
	uint32_t *orig = e->chain_entry, *start, *to_ret2, *ret2;
	tj_sites_t sites = { .n = 0 };

	if (orig == NULL || !tj_chain_on || teak_jit_mode != 1 || e->blk.ends_block_repeat || tj_nlinks + TJ_DYN > TJ_MAX_LINKS ||
		TJ_CODE_BYTES / 4 - tj_code_used < 1024)
		return NULL;
	tjb.start = tjb.p = tj_code + tj_code_used;
	tjb.end = tj_code + TJ_CODE_BYTES / 4;
	tjb.overflow = false;
	start = tjb.p;
	tj_mov32(R1, e->blk.instruction_count);
	tj_str(R1, RCORE, TJ_OFF(batch_block_cycles));
	tj_mov(R0, RCORE);
	tj_mov32(R1, (uint32_t) (uintptr_t) e->kern);
	tj_mov32(R2, e->kdelta);
	tj_call((const void *) tk_call);
	tj_dpi(DP_CMP, 1, 0, R0, 1);
	tj_b_c(C_EQ, orig);
	tj_dpi(DP_CMP, 1, 0, R0, 2);
	to_ret2 = tj_b_c(C_EQ, NULL);
	tj_c.core = core;
	tj_c.blk = &e->blk;
	tj_emit_chain_tail(&tj_c, NULL, 0, &sites, e, false, NULL, 0);
	ret2 = tjb.p;
	tj_dpi(DP_MOV, 0, R0, 0, 2);
	tj_pop(0x8FF8);
	tj_patch(to_ret2, ret2);
	for (unsigned k = 0; k < sites.n; k++)
		tj_patch(sites.site[k], ret2);
	if (tjb.overflow)
		return NULL;
	__builtin___clear_cache((char *) start, (char *) tjb.p);
	tj_code_used = (size_t) (tjb.p - tj_code);
	return start;
}

static tj_entry_t *tj_build(teak_tcg_core_t *core, unsigned h, uint32_t end, uint32_t start) {
	tj_entry_t *e;

	if (!tj_code_init()) {
		teak_jit_mode = 0;
		return NULL;
	}
	if (TJ_CODE_BYTES / 4 - tj_code_used < 65536)
		tj_flush();
	static tj_entry_t *scratch;
	if (scratch == NULL)
		scratch = calloc(1, sizeof(*scratch) + TEAK_TCG_MAX_BLOCK_INSTRUCTIONS * sizeof(teak_insn_t));
	if (scratch == NULL)
		return NULL;
	memset(scratch, 0, sizeof(*scratch));
	if (!tj_fill(core, scratch, end, start, false, false))
		return NULL;
	/* shrink: copy the entry with its n instruction records and repoint the block at them */
	size_t n = scratch->blk.instruction_count;
	e = malloc(sizeof(*e) + n * sizeof(teak_insn_t));
	if (e == NULL)
		return NULL;
	memcpy(e, scratch, sizeof(*e) + n * sizeof(teak_insn_t));
	for (size_t i = 0; i < n; i++)
		e->blk.instructions[i] = &e->insn[i];
	e->code = tj_compile(core, e, teak_jit_mode == 2);	/* after the move: the code embeds &e->insn[i] */
	if (e->code == NULL) {
		free(e);
		return NULL;
	}
	e->kern = tk_match(core, &e->blk, &e->kdelta);
	if (e->kern != NULL)
		e->chain_entry = tj_kernel_entry(core, e);	/* NULL: entered from C only */
	if (tj_tab[h + 1] != NULL) {
		tj_forget(tj_tab[h + 1]);
		free(tj_tab[h + 1]);	/* two-way: the older entry moves to the second way */
	}
	tj_tab[h + 1] = tj_tab[h];
	tj_tab[h] = e;
	return e;
}

static void tj_diff_exec(teak_tcg_core_t *core, tj_entry_t *e, size_t max_cycles);

uint64_t tj_entries_c;	/* translated code entered from C (slice loop) */
uint32_t tj_stop_key[64], tj_stop_cnt[64];	/* statistics: chain stops by successor pc | lp << 16 | reason << 20 */
uint64_t tj_link_why[3];	/* link requests: successor not chainable, context slot replaced, - */
uint64_t tj_stop_why[6];	/* chains back in C: request, interrupt, budget, static link miss, dynamic link miss, other */
static void tj_exec(teak_tcg_core_t *core, tj_entry_t *e, size_t max_abs, unsigned h) {
	iblock_t *block = &e->blk;
	uint32_t cycles;
	size_t max_cycles = max_abs - core->last_block_cycles;

	if (teak_jit_mode == 2) {
		tj_diff_exec(core, e, max_cycles);
		return;
	}
	if (tj_want_link != NULL) {	/* a chain tail missed its link to this block: link it */
		tj_link_t *l = tj_want_link;
		tj_want_link = NULL;
		static int dbg_pc = -2, dbg_n;
		if (dbg_pc == -2)
			dbg_pc = getenv("EL71_DSP_LINKDBG") ? (int) strtol(getenv("EL71_DSP_LINKDBG"), NULL, 16) : -1;
		if ((int) e->pc == dbg_pc && dbg_n++ < 40) {
			fprintf(stderr, "linkdbg: pc %04x dyn %x slots %u owner %04x chain %p kern %p repeat %u/%u ctx %x lp %u bcn %u",
				e->pc, l->dynamic, l->slots, l->owner ? l->owner->pc : 0xFFFF, e->chain_entry, (void *) e->kern,
				e->repeat, core->state.repeat_active, core->program_context, e->lp, e->bcn);
			for (unsigned k = 0; k < (l->dynamic ? TJ_DYN : l->slots); k++)
				fprintf(stderr, " [%u pc %04x ctx %x key %x code %p]", k, l[k].pc, l[k].ctx, l[k].key, l[k].code);
			fprintf(stderr, "\n");
		}
		if (l->dynamic && e->chain_entry != NULL) {	/* a TJ_DYN group: the slot is a hash of the target pc */
			unsigned g = TJ_DYN_HASH(e->pc), k = TJ_DYN;
			uint32_t want = (tj_ctx_key(e->pc, core->program_context) & 0x40000000U) ? core->program_context :
				0xFFFFFFFFU;
			uint32_t wkey = (uint32_t) e->lp | (uint32_t) e->bcn << 8;
			/* this target's slot under this context and key, else a free one, else replace (round robin) */
			for (unsigned w = 0; w < TJ_DYN_WAYS && k == TJ_DYN; w++)
				if (l[g + w].pc == e->pc && l[g + w].ctx == want && l[g + w].key == wkey)
					k = g + w;
			for (unsigned w = 0; w < TJ_DYN_WAYS && k == TJ_DYN; w++)
				if (l[g + w].code == NULL)
					k = g + w;
			if (k == TJ_DYN) {
				k = g + l->rr % TJ_DYN_WAYS;
				l->rr = (uint16_t) (l->rr + 1);
				tj_link_why[1]++;
			}
			l += k;
			l->code = NULL;	/* (re)linked below */
			l->target = NULL;
			l->pc = e->pc;
		} else if (l->slots > 1 && e->chain_entry != NULL) {	/* a static group: a free slot or this context's */
			uint32_t want = (tj_ctx_key(e->pc, core->program_context) & 0x40000000U) ? core->program_context :
				0xFFFFFFFFU;
			uint32_t wkey = (uint32_t) e->lp | (uint32_t) e->bcn << 8;
			unsigned k;
			for (k = 0; k < l->slots && l[k].code != NULL && (l[k].ctx != want || l[k].key != wkey); k++)
				;
			if (k == l->slots) {
				k = l->rr % l->slots;
				l->rr = (uint16_t) (k + 1);
				tj_link_why[1]++;
			}
			l += k;
			l->code = NULL;	/* relinked below (or stays unlinked) */
			l->target = NULL;
		}
		if (e->chain_entry == NULL)
			tj_link_why[0]++;
		if (e->chain_entry != NULL && l->pc == e->pc && !e->repeat && !core->state.repeat_active) {
			l->code = e->chain_entry;
			l->target = e;
			l->key = (uint32_t) e->lp | (uint32_t) e->bcn << 8;
			l->kend = e->end;
			l->kstart = e->start;
			l->endoff = e->lp ? TJ_S(block_repeat_end) + 4 * teak_block_repeat_slot(e->bcn) : 0;
			/* the predecessor's own guards still hold at its end and cover this block's: straight into the body */
			const tj_entry_t *o = l->owner;
			if (e->body_entry != NULL && e->kern == NULL && o != NULL && o->keeps_modes &&
				(e->gmask & ~o->gmask) == 0) {
				bool same = true;
				for (int g = 0; g < TJ_G_COUNT; g++)
					if ((e->gmask >> g & 1) && e->gval[g] != o->gval[g])
						same = false;
				if (same) {
					l->code = e->body_entry;
					tj_link_why[2]++;
				}
			}
			/* a successor outside the banked ROM does not depend on the bank: any program context */
			l->ctx = (tj_ctx_key(e->pc, core->program_context) & 0x40000000U) ? core->program_context : 0xFFFFFFFFU;
			l->epoch = tj_epoch;
			tj_links_made++;
		}
	}
	cycles = block_cycles(core, block);
	core->batch_iterations = 0;
	core->batch_block_cycles = cycles;
	core->batch_cycles_remaining = MAX(max_cycles, (size_t) cycles);
	core->repeat_stop_repc = repeat_stop_repc(core, block, cycles, max_cycles);
	core->chain_cycle_limit = (uint32_t) max_abs;
	tj_entries_c++;
	/* requests pending at entry: the first writing instruction leaves, as in the interpreter (in chains the tails
	 * check them before every block) */
	core->jit_wexit = qatomic_read(&core->state.exit_request) | qatomic_read(&core->state.interrupt_request);
	int rc = e->kern != NULL ? tk_call(core, e->kern, e->kdelta) : e->code(core);
	if (rc == 2) {	/* chained: the last block's epilogue is done; why did the chain stop (stats) */
		teak_state_t *s = &core->state;
		tj_stop_at[tj_last_stop < TJ_STOP_N ? tj_last_stop : 0]++;
		if (tj_last_stop == TJ_STOP_KEY || tj_last_stop == TJ_STOP_STATIC || tj_last_stop == TJ_STOP_DYN) {
			/* statistics: where (successor pc, lp, reason) */
			uint32_t key = (s->pc & 0xFFFFU) | (uint32_t) s->lp << 16 | tj_last_stop << 20;
			unsigned i = (key * 2654435761u) >> 26;
			if (tj_stop_key[i] != key && tj_stop_cnt[i] < 4) {
				tj_stop_key[i] = key;
				tj_stop_cnt[i] = 0;
			}
			if (tj_stop_key[i] == key)
				tj_stop_cnt[i]++;
		}
		tj_last_stop = TJ_STOP_N;
		uint32_t pend = (s->pending_interrupts | s->interrupt_lines);
		if ((s->exit_request | s->interrupt_request) != 0)
			tj_stop_why[0]++;
		else if ((pend & 8) || (s->ie && (pend & s->interrupt_mask & 7)))
			tj_stop_why[1]++;
		else if (core->last_block_cycles >= core->chain_cycle_limit)
			tj_stop_why[2]++;
		else if (tj_want_link != NULL)
			tj_stop_why[tj_want_link->dynamic ? 4 : 3]++;
		else
			tj_stop_why[5]++;
		return;
	}
	if (rc != 0) {
		teak_jit_stats[3]++;
		execute_block(core, block, max_cycles);
		if (++e->bails > 16 && e->bails > e->runs / 4) {	/* the guarded mode changed for good: retranslate */
			unsigned base = h & ~1U;
			if (tj_tab[base] == e)
				tj_drop(base);
			else if (tj_tab[base + 1] == e)
				tj_drop(base + 1);
		}
		return;
	}
	e->runs++;
	teak_jit_stats[0]++;
	{	/* debug (EL71_DSP_RC0DBG=pc): where chains started at pc end with rc 0 (final pc histogram) */
		static int dbg = -2;
		static uint32_t hpc[16], hcnt[16];
		if (dbg == -2)
			dbg = getenv("EL71_DSP_RC0DBG") ? (int) strtol(getenv("EL71_DSP_RC0DBG"), NULL, 16) : -1;
		if (dbg >= 0 && (int) (e->pc & 0xFFFF) == dbg) {
			uint32_t k = core->state.pc | (uint32_t) core->state.exit_reason << 20 | (uint32_t) (core->jit_wexit != 0) << 24;
			unsigned i;
			for (i = 0; i < 16 && hcnt[i] && hpc[i] != k; i++)
				;
			if (i < 16) {
				hpc[i] = k;
				if (++hcnt[i] % 20000 == 0)
					fprintf(stderr, "rc0dbg: start %04x -> end pc %04x reason %u wexit %u: %u\n", dbg, k & 0xFFFF,
						(k >> 20) & 0xF, k >> 24, hcnt[i]);
			}
		}
	}
	{	/* statistics: blocks that returned to C without a chain tail (block pc | kind << 20) */
		uint32_t key = e->pc | (uint32_t) (8 + tj_block_kind(&e->blk)) << 20;
		unsigned i = (key * 2654435761u) >> 26;
		if (tj_stop_key[i] != key && tj_stop_cnt[i] < 4) {
			tj_stop_key[i] = key;
			tj_stop_cnt[i] = 0;
		}
		if (tj_stop_key[i] == key)
			tj_stop_cnt[i]++;
	}
	if (e->lp)
		teak_jit_stats[10]++;
	if (e->repeat || e->blk.repeat_resume || (e->blk.iflags[0] & IF_REPEAT))
		teak_jit_stats[11]++;
	block_epilogue(core, block);
}

static void tj_init_mode(void) {
	const char *v = getenv("EL71_DSP_JIT");
	const char *nn = getenv("EL71_DSP_JIT_NONATIVE");
	if (v == NULL || *v == 0)
		teak_jit_mode = TEAK_JIT_DEFAULT;
	else if (!strcmp(v, "diff"))
		teak_jit_mode = 2;
	else
		teak_jit_mode = atoi(v) != 0;
	tj_force_fallback = nn != NULL && atoi(nn) != 0;
	tj_rc_enabled = !(getenv("EL71_DSP_JIT_RC") && atoi(getenv("EL71_DSP_JIT_RC")) == 0);
	tj_xs_on = !(getenv("EL71_DSP_JIT_XS") && atoi(getenv("EL71_DSP_JIT_XS")) == 0);
	tj_dse_on = !(getenv("EL71_DSP_JIT_DSE") && atoi(getenv("EL71_DSP_JIT_DSE")) == 0);
	tj_flat_on = !(getenv("EL71_DSP_JIT_FLAT") && atoi(getenv("EL71_DSP_JIT_FLAT")) == 0);
	tj_ovf_on = !(getenv("EL71_DSP_JIT_OVF") && atoi(getenv("EL71_DSP_JIT_OVF")) == 0);
	tj_pf_on = !(getenv("EL71_DSP_JIT_PF") && atoi(getenv("EL71_DSP_JIT_PF")) == 0);
	tj_chain_on = teak_jit_mode == 1 && teak_prof_cycles == NULL && teak_trace_ring == NULL &&
		!(getenv("EL71_DSP_JIT_CHAIN") && atoi(getenv("EL71_DSP_JIT_CHAIN")) == 0);
	if (tj_chain_on && tj_links == NULL)
		tj_links = calloc(TJ_MAX_LINKS, sizeof(tj_link_t));
	if (tj_links == NULL)
		tj_chain_on = false;
	if (getenv("EL71_DSP_JIT_MAP")) {
		char path[512];
		snprintf(path, sizeof path, "%s.map", getenv("EL71_DSP_JIT_MAP"));
		tj_map_file = fopen(path, "w");
		snprintf(path, sizeof path, "%s.code", getenv("EL71_DSP_JIT_MAP"));
		tj_code_file = fopen(path, "wb");
		if (tj_map_file == NULL || tj_code_file == NULL)
			tj_map_file = NULL;
	}
}

/* run one block through the JIT if it is (or becomes) translated; false: let the interpreter run it */
static bool tj_try(teak_tcg_core_t *core, size_t max_cycles) {	/* max_cycles: the slice limit (absolute) */
	teak_state_t *s = &core->state;
	uint8_t slot;
	uint32_t end, start, pc, ctx;
	unsigned h;
	tj_entry_t *e;

	if (__builtin_expect(core->jit_flat_gen != teak_data_flat_gen, 0)) {
		static uintptr_t last;
		uintptr_t b = tj_flat_compute(core);
		if (b != last && last != 0)
			tj_flush();	/* translations made for another layout */
		last = b;
		core->jit_flat = b;
		core->jit_flat_gen = teak_data_flat_gen;
	}
	if (tj_links_epoch != tj_epoch) {
		teak_jit_rc_stats[4]++;
		/* something was dropped or invalidated since: unlink everything (every such event leaves translated code
		 * through an exit request or happens here in C, so no chain runs over a stale link meanwhile) */
		for (unsigned k = 0; k < tj_nlinks; k++) {	/* the slots stay owned by their code: only unlink */
			tj_links[k].code = NULL;
			tj_links[k].target = NULL;
			if (tj_links[k].dynamic)
				tj_links[k].pc = 0xFFFFFFFFU;
		}
		tj_want_link = NULL;
		tj_links_epoch = tj_epoch;
		tj_links_pepoch = tj_pepoch;
		memset(tj_l1, 0, sizeof(tj_l1));	/* entries may have been freed or moved */
	} else if (tj_links_pepoch != tj_pepoch) {
		/* program pages were written: only the links into translations that are now stale (C lookups check the
		 * generations themselves; such a page write always leaves translated code through an exit request) */
		teak_jit_rc_stats[4]++;
		for (unsigned k = 0; k < tj_nlinks; k++) {
			const tj_entry_t *t = tj_links[k].target;
			if (tj_links[k].code != NULL && t != NULL && (t->ggen != tj_ggen || t->gen0 != tj_pgen[t->page0] ||
				t->gen1 != tj_pgen[t->page1])) {
				tj_links[k].code = NULL;
				tj_links[k].target = NULL;
				if (tj_links[k].dynamic)
					tj_links[k].pc = 0xFFFFFFFFU;
			}
		}
		tj_links_pepoch = tj_pepoch;
	}
	if (s->fetch_split_pending)
		return false;
	if (tj_owner != core->cache_id) {
		tj_owner = core->cache_id;
		tj_invalidate_all();
	}
	slot = teak_block_repeat_slot(s->bcn);
	end = s->lp ? s->block_repeat_end[slot] : 0;
	start = s->lp ? s->block_repeat_start[slot] : 0;
	pc = s->pc;
	ctx = tj_ctx_key(pc, core->program_context);
	/* small direct-mapped front cache (the slice loop starts at the same few blocks over and over) */
	e = tj_l1[pc & (TJ_L1 - 1)];
	if (e != NULL && e->pc == pc && e->ctx == ctx && e->repeat == s->repeat_active && e->lp == s->lp &&
		e->bcn == s->bcn && e->end == end && e->start == start && e->ggen == tj_ggen &&
		e->gen0 == tj_pgen[e->page0] && e->gen1 == tj_pgen[e->page1]) {
		tj_exec(core, e, max_cycles, tj_l1_slot[pc & (TJ_L1 - 1)]);
		return true;
	}
	h = tj_hash(pc, ctx, end, s);
	for (unsigned way = 0; way < 2; way++) {
		e = tj_tab[h + way];
		if (e == NULL || e->pc != pc || e->ctx != ctx || e->repeat != s->repeat_active || e->lp != s->lp ||
			e->bcn != s->bcn || e->end != end || e->start != start)
			continue;
		if (e->ggen == tj_ggen && e->gen0 == tj_pgen[e->page0] && e->gen1 == tj_pgen[e->page1]) {
			if (way != 0) {	/* most recently used first */
				tj_tab[h + 1] = tj_tab[h];
				tj_tab[h] = e;
			}
			tj_l1[pc & (TJ_L1 - 1)] = e;
			tj_l1_slot[pc & (TJ_L1 - 1)] = h;
			tj_exec(core, e, max_cycles, h);
			return true;
		}
		teak_jit_stats[8]++;
		tj_drop(h + way);
	}
	if (tj_tab[h] != NULL && tj_tab[h + 1] != NULL)
		teak_jit_stats[9]++;
	if (tj_nojit[h] && tj_nojit_pc[h] == pc)
		return false;
	if (++tj_hits[h] < TJ_HOT)
		return false;
	tj_hits[h] = 0;
	e = tj_build(core, h, end, start);
	if (e == NULL) {
		if (core->translation_error == TEAK_TRANSLATION_ERROR_NONE) {
			tj_nojit[h] = 1;
			tj_nojit_pc[h] = pc;
		}
		core->translation_error = TEAK_TRANSLATION_ERROR_NONE;	/* the interpreter decodes again and reports */
		core->translation_error_address = s->pc;
		teak_jit_stats[4]++;
		return false;
	}
	tj_exec(core, e, max_cycles, h);
	return true;
}

/* ---------------------------------------------------------------------------------------------- diff mode */
static teak_tcg_core_t tj_snap0, tj_snapref;
static unsigned tj_diff_reports;

static void tj_ram_store(teak_tcg_core_t *core, uint16_t address, uint16_t value) {
	uint16_t *page = core->data_map.write_pages[address >> TEAK_DATA_PAGE_SHIFT];
	if (page != NULL)
		page[address & (TEAK_DATA_PAGE_WORDS - 1)] = value;
}

/* core = snap, keeping the fields other threads / peripherals set asynchronously */
static void tj_restore(teak_tcg_core_t *core, const teak_tcg_core_t *snap) {
	uint32_t pi = qatomic_read(&core->state.pending_interrupts), il = qatomic_read(&core->state.interrupt_lines);
	uint32_t ir = qatomic_read(&core->state.interrupt_request), er = qatomic_read(&core->state.exit_request);
	memcpy(core, snap, offsetof(teak_tcg_core_t, data_map));
	qatomic_set(&core->state.pending_interrupts, pi);
	qatomic_set(&core->state.interrupt_lines, il);
	qatomic_set(&core->state.interrupt_request, ir);
	qatomic_set(&core->state.exit_request, er);
}

static void tj_diff_state_mask(teak_state_t *s) {
	s->pending_interrupts = 0;
	s->interrupt_lines = 0;
	s->interrupt_request = 0;
	s->exit_request = 0;
}

static void tj_diff_report(teak_tcg_core_t *core, tj_entry_t *e, const char *what) {
	teak_jit_stats[6]++;
	if (tj_diff_reports++ >= 200)
		return;
	fprintf(stderr, "dsp-jit: DIFF block %05x (ctx %u, %u insns, rep %u lp %u) %s\n", e->pc, e->ctx,
		e->blk.instruction_count, e->repeat, e->lp, what);
	for (uint32_t i = 0; i < e->blk.instruction_count; i++) {
		const teak_insn_t *in = e->blk.instructions[i];
		fprintf(stderr, "dsp-jit:   %04x: %04x op %u reg %u dreg %u ar %u step %u alu %u mul %u moda %u cond %u\n",
			in->address, in->word, in->opcode, in->register_code, in->destination_register_code,
			in->address_register, in->step, in->alu_operation, in->multiply_operation, in->moda_operation,
			in->condition);
	}
	const uint8_t *a = (const uint8_t *) &tj_snapref, *b = (const uint8_t *) core;
	for (size_t k = 0; k < offsetof(teak_tcg_core_t, data_map); k++)
		if (a[k] != b[k])
			fprintf(stderr, "dsp-jit:   core+%zu: interp %02x jit %02x\n", k, a[k], b[k]);
}

static uint32_t tj_map_hash(const teak_tcg_core_t *core) {
	const uintptr_t *p = (const uintptr_t *) &core->data_map;
	uint32_t h = 0;
	for (size_t k = 0; k < sizeof(core->data_map) / sizeof(uintptr_t); k++)
		h = h * 31 + (uint32_t) p[k];
	return h;
}

static void tj_diff_exec(teak_tcg_core_t *core, tj_entry_t *e, size_t max_cycles) {
	iblock_t *block = &e->blk;
	size_t len = offsetof(teak_tcg_core_t, data_map);
	uint32_t cycles;
	char why[160];
	bool bad = false;

	teak_jit_stats[5]++;
	uint32_t map_hash = tj_map_hash(core);
	extern uint32_t teak_data_map_version;
	uint32_t map_version = teak_data_map_version;
	memcpy(&tj_snap0, core, len);
	tj_log_n[0] = tj_log_n[1] = 0;
	tj_replay_pos = 0;
	tj_replay_req_pos = 0;
	tj_log_bad = false;
	tj_phase = TJ_PHASE_REC;
	execute_block(core, block, max_cycles);
	tj_phase = TJ_PHASE_OFF;
	memcpy(&tj_snapref, core, len);
	for (int k = (int) tj_log_n[0] - 1; k >= 0; k--)
		if (tj_log[0][k].kind == TJ_LOG_RAMW)
			tj_ram_store(core, tj_log[0][k].address, tj_log[0][k].old_value);
	tj_restore(core, &tj_snap0);

	tj_phase = TJ_PHASE_REPLAY;
	cycles = block_cycles(core, block);
	core->batch_iterations = 0;
	core->batch_block_cycles = cycles;
	core->batch_cycles_remaining = MAX(max_cycles, (size_t) cycles);
	core->repeat_stop_repc = repeat_stop_repc(core, block, cycles, max_cycles);
	int rc = e->kern != NULL ? tk_call(core, e->kern, e->kdelta) : e->code(core);
	if (rc == 0)
		block_epilogue(core, block);
	tj_phase = TJ_PHASE_OFF;

	if (rc != 0) {
		snprintf(why, sizeof why, "bail");
	} else if (tj_snapref.program_context != tj_snap0.program_context || tj_map_hash(core) != map_hash ||
		teak_data_map_version != map_version) {
		teak_jit_stats[5]--;	/* bank switch inside the block: the replay cannot reproduce it, not compared */
	} else {
		teak_state_t sa = tj_snapref.state, sb = core->state;
		tj_diff_state_mask(&sa);
		tj_diff_state_mask(&sb);
		why[0] = 0;
		if (memcmp(&sa, &sb, sizeof sa) != 0) {
			bad = true;
			snprintf(why, sizeof why, "state");
		} else if (tj_snapref.last_block_cycles != core->last_block_cycles ||
			tj_snapref.advanced_cycles != core->advanced_cycles || tj_snapref.wait_cycles != core->wait_cycles ||
			tj_snapref.batch_block_cycles != core->batch_block_cycles ||
			tj_snapref.synchronization_cycle != core->synchronization_cycle ||
			tj_snapref.synchronization_access != core->synchronization_access ||
			tj_snapref.synchronization_valid != core->synchronization_valid) {
			bad = true;
			snprintf(why, sizeof why, "cycles");
		} else if (tj_log_bad) {
			bad = true;
			snprintf(why, sizeof why, "mmio read sequence");
		} else {
			/* data writes (RAM and MMIO) in order */
			unsigned i0 = 0, i1 = 0;
			for (;;) {
				while (i0 < tj_log_n[0] && tj_log[0][i0].kind != TJ_LOG_RAMW && tj_log[0][i0].kind != TJ_LOG_MMIOW)
					i0++;
				while (i1 < tj_log_n[1] && tj_log[1][i1].kind != TJ_LOG_RAMW && tj_log[1][i1].kind != TJ_LOG_MMIOW)
					i1++;
				if (i0 >= tj_log_n[0] || i1 >= tj_log_n[1])
					break;
				if (tj_log[0][i0].kind != tj_log[1][i1].kind || tj_log[0][i0].address != tj_log[1][i1].address ||
					tj_log[0][i0].value != tj_log[1][i1].value) {
					bad = true;
					snprintf(why, sizeof why, "write #%u: interp %04x<-%04x, jit %04x<-%04x", i0,
						tj_log[0][i0].address, tj_log[0][i0].value, tj_log[1][i1].address, tj_log[1][i1].value);
					break;
				}
				i0++;
				i1++;
			}
			if (!bad && (i0 < tj_log_n[0]) != (i1 < tj_log_n[1])) {
				bad = true;
				snprintf(why, sizeof why, "number of writes");
			}
		}
	}
	if (bad)
		tj_diff_report(core, e, why);
	else if (rc != 0)
		teak_jit_stats[5]--;	/* guard bail: the interpreter's result stands, nothing to compare */
	/* keep the interpreter's result: undo the JIT's RAM writes, redo the interpreter's */
	for (int k = (int) tj_log_n[1] - 1; k >= 0; k--)
		if (tj_log[1][k].kind == TJ_LOG_RAMW)
			tj_ram_store(core, tj_log[1][k].address, tj_log[1][k].old_value);
	for (unsigned k = 0; k < tj_log_n[0]; k++)
		if (tj_log[0][k].kind == TJ_LOG_RAMW)
			tj_ram_store(core, tj_log[0][k].address, tj_log[0][k].value);
	tj_restore(core, &tj_snapref);
}

/* ---------------------------------------------------------------------------------------------- self test
 * teak_jit_selftest(): random states x (random words | mask ROM windows): every translatable block is run by the
 * interpreter and by its translation from the same state; registers, cycle bookkeeping, the whole data memory
 * and the MMIO access sequence must be equal.  Returns the number of mismatches. */
static uint16_t *st_prog, *st_dat;
static uint32_t st_mmio_seq, st_mmio_log[256], st_mmio_n;
static size_t st_adv;
static uint16_t st_pr(void *o, uint32_t a) { return st_prog[a & 0xFFFFU]; }
static void st_pw(void *o, uint32_t a, uint16_t v) { st_prog[a & 0xFFFFU] = v; }
static uint16_t st_dr(void *o, uint32_t a) {
	uint16_t v = (uint16_t) ((a * 2654435761U + st_mmio_seq * 40503U) >> 13);
	if ((a & 0xFF00U) == 0xDE00U) {
		if (st_mmio_n < 256)
			st_mmio_log[st_mmio_n++] = 0x10000U | (a & 0xFFFFU);
		st_mmio_seq++;
		return v;
	}
	return st_dat[a & 0xFFFFU];
}
static teak_tcg_core_t *st_core;	/* the selftest core: MMIO writes may raise an exit request */
static void st_dw(void *o, uint32_t a, uint16_t v) {
	if ((a & 0xFF00U) == 0xDE00U) {
		if (st_mmio_n < 256)
			st_mmio_log[st_mmio_n++] = 0x20000U | (a & 0xFFU) << 8 | 0x80000000U | v;
		if (st_core != NULL && (v & 0xFU) == 0xFU)	/* a register write that stops the core (like DSP_CTRL) */
			qatomic_set(&st_core->state.exit_request, 1);
		return;
	}
	if ((a & 0xFFFFU) < 0x8000U || (a & 0xFFFFU) >= 0x9000U)
		st_dat[a & 0xFFFFU] = v;
}
static void st_ac(void *o, size_t c) { st_adv += c; }

static uint32_t st_rng;
static uint32_t st_rand(void) {
	st_rng ^= st_rng << 13;
	st_rng ^= st_rng >> 17;
	st_rng ^= st_rng << 5;
	return st_rng;
}

static void st_random_state(teak_tcg_core_t *core) {
	teak_state_t *s = &core->state;
	for (int k = 0; k < 2; k++) {
		uint64_t v = (uint64_t) st_rand() << 32 | st_rand();
		switch (st_rand() % 4) {
			case 0: v = (uint64_t) (int64_t) (int32_t) (uint32_t) v; break;
			case 1: v = (uint64_t) (int64_t) (int16_t) v; break;
			default: break;
		}
		s->a[k] = (uint64_t) sx36(v);
		v = (uint64_t) st_rand() << 32 | st_rand();
		if (st_rand() & 1) v = (uint64_t) (int64_t) (int32_t) (uint32_t) v;
		s->b[k] = (uint64_t) sx36(v);
	}
	s->p[0] = st_rand();
	s->product_extension[0] = st_rand() & 1;
	for (int k = 0; k < 8; k++) {
		uint32_t r = st_rand();
		s->r[k] = (r & 7) == 0 ? (uint16_t) (0xDE00U | (r >> 8 & 0xFF)) : (r & 7) == 1 ? (uint16_t) (r >> 8) :
			(uint16_t) (0x0400U + (r >> 8 & 0x3FF));
	}
	s->x[0] = st_rand();
	s->y[0] = st_rand();
	s->sp = 0x0800 + (st_rand() & 0xFF);
	s->shift_value = (st_rand() & 1) ? st_rand() : (uint16_t) ((int) (st_rand() % 41) - 20);
	s->fz = st_rand() & 1; s->fm = st_rand() & 1; s->fn = st_rand() & 1; s->fv = st_rand() & 1;
	s->fe = st_rand() & 1; s->fc0 = st_rand() & 1; s->flm = st_rand() & 1; s->fvl = st_rand() & 1;
	s->fr = st_rand() & 1;
	s->sat = (st_rand() & 3) == 0;
	s->sata = st_rand() & 1;
	s->s = st_rand() & 1;
	s->page = (st_rand() & 3) == 0 ? 0xDE : st_rand() & 0x0F;
	s->product_shift = st_rand() & 3;
	s->modi = st_rand() & ((st_rand() & 1) ? 0xF : 0x1FF);
	s->modj = st_rand() & ((st_rand() & 1) ? 0xF : 0x1FF);
	s->stepi = st_rand() & 0x7F;
	s->stepj = st_rand() & 0x7F;
	s->modulo_enable = st_rand() & 0x3F;
	s->cpc = (st_rand() & 7) != 0;
	s->ie = st_rand() & 1;
	s->iu[0] = st_rand() & 1;
	s->iu[1] = st_rand() & 1;
	s->mixp = st_rand();
	s->repc = st_rand() % 12;
	s->repeat_active = (st_rand() & 7) == 0;
	s->lp = 0;
	s->bcn = 0;
	if ((st_rand() & 7) == 0) {
		s->lp = 1;
		s->bcn = 1;
		s->block_repeat_start[0] = 0x100;
		s->block_repeat_end[0] = 0x100 + st_rand() % 24;
		s->block_repeat_lc[0] = st_rand() % 4;
	}
	teak_update_modulo_steps(s);
	qatomic_set(&s->exit_request, (st_rand() & 15) == 0);
	qatomic_set(&s->interrupt_request, (st_rand() & 15) == 0);
}

extern const uint8_t dsplle_prom_0801[] __attribute__((weak));

int teak_jit_selftest(unsigned iterations, uint32_t seed, int verbose) {
	static teak_tcg_core_t core0, ref, ref0;
	tj_entry_t *entp;
#define ent (*entp)
	teak_tcg_core_t *core = &core0;
	uint16_t *prog0, *dat0, *datref, *progref;
	uint32_t ref_mmio[256], ref_mmio_n;
	size_t ref_adv;
	unsigned fails = 0, tested = 0, native_insns = 0, total_insns = 0;
	int saved_mode = teak_jit_mode;

	st_rng = seed ? seed : 1;
	st_prog = calloc(0x10000, 2);
	st_dat = calloc(0x10000, 2);
	prog0 = calloc(0x10000, 2);
	dat0 = calloc(0x10000, 2);
	datref = calloc(0x10000, 2);
	progref = calloc(0x10000, 2);
	if (!tj_code_init())
		return -1;
	if (tj_links == NULL)
		tj_links = calloc(TJ_MAX_LINKS, sizeof(tj_link_t));
	teak_memory_t m = { .program = { NULL, st_pr, st_pw, NULL }, .data = { NULL, st_dr, st_dw, NULL },
		.y_space_base = 0xEC00, .advance_cycles = st_ac, .cycle_sensitive_base = 0xDE00, .cycle_sensitive_size = 0x100,
		.wait_state_base = 0xD000, .wait_state_size = 0x0C00, .wait_state_cycles = 2 };
	teak_tcg_init(core, &m);
	st_core = core;
	teak_data_map_read(core, 0, 0xDE00, st_dat);
	teak_data_map_write(core, 0, 0x8000, st_dat);
	teak_data_map_write(core, 0x9000, 0x4E00, st_dat + 0x9000);
	teak_data_map_read(core, 0xDF00, 0x2100, st_dat + 0xDF00);
	teak_data_map_write(core, 0xDF00, 0x2100, st_dat + 0xDF00);
	teak_jit_mode = 1;

	for (unsigned it = 0; it < iterations; it++) {
		uint32_t kind = st_rand() % 4;
		for (unsigned k = 0; k < 0x10000; k++)
			st_dat[k] = (uint16_t) st_rand();
		memset(st_prog, 0, 0x20000);
		for (unsigned k = 0; k < 96; k++) {
			uint16_t w = (uint16_t) st_rand();
			if (kind != 0 && dsplle_prom_0801 != NULL) {
				static uint32_t base;
				if (k == 0)
					base = st_rand() % (0x20000 - 128);
				w = (uint16_t) (dsplle_prom_0801[2 * (base + k)] | dsplle_prom_0801[2 * (base + k) + 1] << 8);
			}
			st_prog[0x100 + k] = w;
		}
		if (kind == 3) {	/* rep #n; X */
			st_prog[0x100] = (uint16_t) (0x0C00 | (st_rand() & 0x1F));
			if (st_rand() & 1) {	/* rep; mov REG, (rn)+-: the fill fast path */
				static const uint8_t regs[] = { 0, 1, 2, 3, 4, 5, 6, 7, 13, 16, 17, 18, 19, 24, 25, 26, 27, 28, 29, 31 };
				st_prog[0x101] = (uint16_t) (0x1800 | regs[st_rand() % sizeof regs] << 5 | (st_rand() & 3) << 3 |
					(st_rand() & 7));
			}
		}
		teak_tcg_reset(core, 0x100);
		teak_tcg_invalidate_all(core);
		st_random_state(core);
		core->state.pc = 0x100;
		if (dsplle_prom_0801 != NULL && st_rand() % 3 == 0) {
			/* whole-slice test: the mask ROM at its addresses (bank 0..2), a random entry point, a few thousand
			 * cycles through teak_tcg_execute_slice with the interpreter and with the JIT (+ chaining) */
			uint32_t bank = st_rand() % 3, budget = 500 + st_rand() % 6000;
			if (getenv("EL71_JIT_SLICE_BUDGET"))
				budget = (uint32_t) atoi(getenv("EL71_JIT_SLICE_BUDGET"));
			for (uint32_t k = 0; k < 0x8000; k++)
				st_prog[0x2000 + k] = (uint16_t) (dsplle_prom_0801[2 * k] | dsplle_prom_0801[2 * k + 1] << 8);
			for (uint32_t k = 0; k < 0x6000; k++) {
				uint32_t w = 0x8000 + bank * 0x6000 + k;
				st_prog[0xA000 + k] = (uint16_t) (dsplle_prom_0801[2 * w] | dsplle_prom_0801[2 * w + 1] << 8);
			}
			core->state.pc = 0x2000 + st_rand() % 0xE000;
			if (st_rand() % 2 == 0) {	/* a C kernel's loop (teak_kernels.h), bank 1 */
				static const uint16_t heads[] = { 0xE26C, 0xE3E2, 0xE3F4, 0xE406, 0xDE09, 0xF768, 0xDDDE, 0xE4A5,
					0xE4E5 };
				bank = 1;
				for (uint32_t k = 0; k < 0x6000; k++) {
					uint32_t w = 0x8000 + bank * 0x6000 + k;
					st_prog[0xA000 + k] = (uint16_t) (dsplle_prom_0801[2 * w] | dsplle_prom_0801[2 * w + 1] << 8);
				}
				core->state.pc = heads[st_rand() % ARRAY_SIZE(heads)];
				if (st_rand() % 2 == 0) {	/* re-entered through chain links: 0x100: call SUB; br 0x100 */
					static const uint16_t subs[] = { 0xE3DF, 0xE268, 0xDDFF, 0xDDDE, 0xE495 };
					st_prog[0x100] = 0x41C0;
					st_prog[0x101] = subs[st_rand() % ARRAY_SIZE(subs)];
					st_prog[0x102] = 0x4180;
					st_prog[0x103] = 0x0100;
					core->state.pc = 0x100;
					core->state.a[1] = 1 + st_rand() % 5;
					core->state.sp = (uint16_t) (0x0800 + (st_rand() & 0xFF));
				}
				if (st_rand() % 3 != 0)
					core->state.r[5] = (uint16_t) (st_rand() % 8);
				if (st_rand() % 3 != 0)
					core->state.r[0] = (uint16_t) (0x0400U + (st_rand() & 0x3FF));
				if (st_rand() % 2 == 0)	/* the kernels' usual mode: no modulo on r0..r5 */
					core->state.modulo_enable = 0;
				teak_update_modulo_steps(&core->state);
			}
			core->state.lp = 0;
			core->state.bcn = 0;
			core->state.repeat_active = 0;
			qatomic_set(&core->state.exit_request, 0);
			qatomic_set(&core->state.interrupt_request, 0);
			core->state.ie = 0;
			teak_tcg_invalidate_all(core);
			static teak_tcg_core_t s0, sa;
			memcpy(&s0, core, sizeof(*core));
			memcpy(prog0, st_prog, 0x20000);
			memcpy(dat0, st_dat, 0x20000);
			uint32_t mmio_a[256], mmio_an = 0;
			size_t adv_a = 0;
			bool ok_a = true, ok_b = true;
			for (int pass = 0; pass < 2; pass++) {
				memcpy(core, &s0, sizeof(*core));
				memcpy(st_prog, prog0, 0x20000);
				memcpy(st_dat, dat0, 0x20000);
				st_mmio_seq = 0; st_mmio_n = 0; st_adv = 0;
				tj_flush();
				teak_tcg_invalidate_all(core);	/* the decode caches saw the other pass's program writes */
				teak_jit_mode = pass;
				tj_chain_on = pass == 1 && !getenv("EL71_JIT_SLICE_NOCHAIN");
				bool ok = true;
				for (uint32_t done = 0; done < budget && ok;) {
					teak_tcg_service_interrupt(core);
					core->state.exit_reason = TEAK_EXIT_NONE;
					ok = teak_tcg_execute_slice(core, getenv("EL71_JIT_SLICE_STEP") ?
						(size_t) atoi(getenv("EL71_JIT_SLICE_STEP")) : 512);
					done += core->last_block_cycles ? core->last_block_cycles : 1;
					if (getenv("EL71_JIT_SLICE_TRACE"))
						fprintf(stderr, "pass %d done %u pc %04x lc %u r4 %04x r2 %04x fr %u ok %d jstats %llu/%llu\n", pass,
							done, core->state.pc, core->last_block_cycles, core->state.r[4], core->state.r[2],
							core->state.fr, ok, (unsigned long long) teak_jit_stats[0], (unsigned long long) teak_jit_stats[3]);
				}
				if (pass == 0) {
					ok_a = ok;
					memcpy(&sa, core, sizeof(*core));
					memcpy(datref, st_dat, 0x20000);
					memcpy(progref, st_prog, 0x20000);
					memcpy(mmio_a, st_mmio_log, sizeof mmio_a);
					mmio_an = st_mmio_n;
					adv_a = st_adv;
				} else {
					ok_b = ok;
				}
			}
			teak_jit_mode = 1;
			tj_chain_on = false;
			tested++;
			const char *why = NULL;
			if (ok_a != ok_b) why = "slice result";
			else if (memcmp(&sa.state, &core->state, sizeof sa.state) != 0) why = "slice state";
			else if (sa.last_block_cycles != core->last_block_cycles) why = "slice cycles";
			else if (memcmp(datref, st_dat, 0x20000) != 0) why = "slice data";
			else if (mmio_an != st_mmio_n || memcmp(mmio_a, st_mmio_log, mmio_an * 4) != 0 || adv_a != st_adv)
				why = "slice mmio";
			if (why != NULL) {
				fails++;
				if (verbose && fails <= 30) {
					fprintf(stderr, "selftest %u: SLICE MISMATCH %s (start %04x bank %u budget %u, pc interp %04x jit %04x)\n",
						it, why, s0.state.pc, bank, budget, sa.state.pc, core->state.pc);
					const uint8_t *a = (const uint8_t *) &sa.state, *b = (const uint8_t *) &core->state;
					for (size_t k = 0; k < sizeof sa.state; k++)
						if (a[k] != b[k])
							fprintf(stderr, "   state+%zu: interp %02x jit %02x\n", k, a[k], b[k]);
				}
			}
			continue;
		}
		/* translate */
		core->translation_error = TEAK_TRANSLATION_ERROR_NONE;
		/* the production path: tj_build (decode, move into a sized entry, translate) into slot 0 */
		entp = tj_build(core, 0, core->state.lp ? core->state.block_repeat_end[0] : 0,
			core->state.lp ? core->state.block_repeat_start[0] : 0);
		if (entp == NULL)
			continue;
		if ((st_rand() & 3) == 0) {	/* run the translation in another mode: its guards must catch it */
			teak_state_t *ms = &core->state;
			switch (st_rand() % 6) {
				case 0: ms->sat ^= 1; break;
				case 1: ms->sata ^= 1; break;
				case 2: ms->modulo_enable ^= (uint8_t) (1U << (st_rand() % 6)); break;
				case 3: ms->stepi = st_rand() & 0x7F; ms->stepj = st_rand() & 0x7F; break;
				case 4: ms->modi = st_rand() & 0x1FF; ms->modj = st_rand() & 0x1FF; break;
				default: ms->product_shift = (ms->product_shift + 1) & 3; break;
			}
			teak_update_modulo_steps(ms);
		}
		tested++;
		total_insns += ent.blk.instruction_count;
		size_t max_cycles = (st_rand() & 1) ? 4096 : 1 + st_rand() % 8;
		/* interpreter */
		memcpy(&ref0, core, sizeof(*core));
		memcpy(prog0, st_prog, 0x20000);
		memcpy(dat0, st_dat, 0x20000);
		st_mmio_seq = 0; st_mmio_n = 0; st_adv = 0;
		core->last_block_cycles = 0; core->advanced_cycles = 0; core->synchronization_valid = false; core->wait_cycles = 0;
		ref0 = *core;
		execute_block(core, &ent.blk, max_cycles);
		ref = *core;
		memcpy(datref, st_dat, 0x20000);
		memcpy(progref, st_prog, 0x20000);
		memcpy(ref_mmio, st_mmio_log, sizeof ref_mmio);
		ref_mmio_n = st_mmio_n;
		ref_adv = st_adv;
		/* JIT */
		*core = ref0;
		memcpy(st_prog, prog0, 0x20000);
		memcpy(st_dat, dat0, 0x20000);
		st_mmio_seq = 0; st_mmio_n = 0; st_adv = 0;
		{
			uint32_t cycles = block_cycles(core, &ent.blk);
			core->batch_iterations = 0;
			core->batch_block_cycles = cycles;
			core->batch_cycles_remaining = MAX(max_cycles, (size_t) cycles);
			core->repeat_stop_repc = repeat_stop_repc(core, &ent.blk, cycles, max_cycles);
			core->chain_cycle_limit = (uint32_t) max_cycles;
			core->jit_wexit = core->state.exit_request | core->state.interrupt_request;	/* as tj_exec */
			int rc = ent.code(core);
			if (rc == 1)
				execute_block(core, &ent.blk, max_cycles);	/* guard failed: tj_exec runs the interpreter */
			else if (rc == 0)
				block_epilogue(core, &ent.blk);
		}
		const char *why = NULL;
		static char buf[200];
		if (memcmp(&ref.state, &core->state, sizeof ref.state) != 0) why = "state";
		else if (ref.last_block_cycles != core->last_block_cycles || ref.advanced_cycles != core->advanced_cycles ||
			ref.wait_cycles != core->wait_cycles || ref.batch_block_cycles != core->batch_block_cycles ||
			ref.synchronization_cycle != core->synchronization_cycle ||
			ref.synchronization_access != core->synchronization_access) why = "cycles";
		else if (memcmp(datref, st_dat, 0x20000) != 0) {
			for (unsigned k = 0; k < 0x10000; k++)
				if (datref[k] != st_dat[k]) {
					snprintf(buf, sizeof buf, "data %04x: interp %04x jit %04x (before %04x)", k, datref[k], st_dat[k], dat0[k]);
					break;
				}
			why = buf;
		} else if (memcmp(progref, st_prog, 0x20000) != 0) why = "program memory";
		else if (ref_mmio_n != st_mmio_n || memcmp(ref_mmio, st_mmio_log, ref_mmio_n * 4) != 0 || ref_adv != st_adv)
			why = "mmio";
		if (why != NULL) {
			fails++;
			if (verbose && fails <= 30) {
				fprintf(stderr, "selftest %u (kind %u, max %zu): MISMATCH %s; block %u insns, repeat %d lp %d simple %d:\n",
					it, kind, max_cycles, why, ent.blk.instruction_count, ref0.state.repeat_active, ref0.state.lp,
					ent.blk.simple);
				for (uint32_t i = 0; i < ent.blk.instruction_count; i++) {
					const teak_insn_t *in = ent.blk.instructions[i];
					fprintf(stderr, "   %04x: %04x %04x op %u reg %u dreg %u ar %u yar %u step %u ystep %u alu %u mul %u moda %u cond %u acc %u src %u dst %u imm %04x\n",
						in->address, in->word, in->expansion, in->opcode, in->register_code, in->destination_register_code,
						in->address_register, in->y_address_register, in->step, in->y_step, in->alu_operation,
						in->multiply_operation, in->moda_operation, in->condition, in->accumulator_index,
						in->source_accumulator, in->destination_accumulator, in->immediate);
				}
				const uint8_t *a = (const uint8_t *) &ref.state, *b = (const uint8_t *) &core->state;
				for (size_t k = 0; k < sizeof ref.state; k++)
					if (a[k] != b[k])
						fprintf(stderr, "   state+%zu: interp %02x jit %02x (before %02x)\n", k, a[k], b[k],
							((const uint8_t *) &ref0.state)[k]);
			}
		}
	}
	(void) native_insns;
	if (verbose)
		fprintf(stderr, "selftest: %u iterations, %u blocks/slices tested (%u insns, %llu fallbacks so far, %llu JIT "
			"block runs from C, %llu links made), %u mismatches\n", iterations, tested, total_insns,
			(unsigned long long) teak_jit_stats[7], (unsigned long long) teak_jit_stats[0],
			(unsigned long long) tj_links_made, fails);
	if (verbose)
		fprintf(stderr, "selftest: register cache: %llu loads forwarded, %llu dead stores, %llu write-backs, %llu "
			"failed\n", (unsigned long long) tjrc.fwd, (unsigned long long) tjrc.dead,
			(unsigned long long) tjrc.flushed, (unsigned long long) tjrc.fails);
	st_core = NULL;
	free(st_prog); free(st_dat); free(prog0); free(dat0); free(datref); free(progref);
	tj_flush();
	teak_jit_mode = saved_mode;
	return (int) fails;
#undef ent
}

#include "teak_kernels.h"

#endif /* __arm__ */

void teak_jit_set_layout(uint32_t rom_base, uint32_t bank_base, uint32_t bank_count) {
	ic_rom_base = rom_base;	/* the decode cache keys (teak_interp.c) */
	ic_bank_base = bank_base;
	ic_bank_count = bank_count;
#ifdef TEAK_JIT
	tj_rom_base = rom_base;
	tj_bank_base = bank_base;
	tj_bank_count = bank_count;
#else
	(void) rom_base;
	(void) bank_base;
	(void) bank_count;
#endif
}
