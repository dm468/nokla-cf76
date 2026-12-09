/* teak_jit_emit.h — tiny ARM (A32, ARMv7-A) machine-code emitter for the Teak block JIT (teak_jit_arm.h).
 * el71-native, GPL-2.0-or-later like the rest of src/dsplle/.  Only what the JIT needs; every encoding is checked
 * against objdump by tests (see teak_jit_arm.h, EL71_DSP_JIT_SELFTEST). */
#ifndef TEAK_JIT_EMIT_H
#define TEAK_JIT_EMIT_H

#include <stdint.h>
#include <stdbool.h>

enum { R0, R1, R2, R3, R4, R5, R6, R7, R8, R9, R10, R11, R12, RSP, RLR, RPC };
enum { C_EQ, C_NE, C_HS, C_LO, C_MI, C_PL, C_VS, C_VC, C_HI, C_LS, C_GE, C_LT, C_GT, C_LE, C_AL };
enum { DP_AND, DP_EOR, DP_SUB, DP_RSB, DP_ADD, DP_ADC, DP_SBC, DP_RSC, DP_TST, DP_TEQ, DP_CMP, DP_CMN, DP_ORR,
	DP_MOV, DP_BIC, DP_MVN };
enum { SH_LSL, SH_LSR, SH_ASR, SH_ROR };

typedef struct tj_buf_t {
	uint32_t *p, *start, *end;
	bool overflow;
} tj_buf_t;

static tj_buf_t tjb;

static inline void tj_w(uint32_t w) {
	if (tjb.p < tjb.end)
		*tjb.p++ = w;
	else
		tjb.overflow = true;
}

static inline uint32_t tj_cc(int c) { return (uint32_t) c << 28; }

/* ---------------------------------------------------------------------------------------------- register cache
 * Store-to-load forwarding and deferred stores of the fields of one base register (the JIT's core pointer), done
 * here in the emitter so every template gets it: while tjrc.on, a store [base, #off] of a cacheable field (the
 * includer's tj_rc_field) is not emitted but remembered as "field in host register r, dirty"; a later load of the
 * same field becomes a register move (or nothing); the store is emitted when r is about to be overwritten, before
 * any branch, call or label (tj_rc_flush), or replaced by a later store of the same field (dead store).  Every
 * emitter reports the host registers it writes (tj_rc_def) BEFORE emitting.  Branches to out-of-line slow-path stubs
 * (tj_b_stub) keep the cache: the stub preserves r0-r3/r12/lr, the C code it calls does not touch cached fields, and
 * no store may be emitted between such a branch and its resume point (checked: tjrc.stub_open). */
typedef struct tj_rc_ent_t {
	int16_t off;
	uint8_t size;	/* 1, 2, 4, 8 (8: register pair reg, reg + 1) */
	int8_t reg;
	bool dirty;
	bool exact;	/* reg holds exactly what a zero-extending load of the field gives */
} tj_rc_ent_t;
#define TJ_RC_N	32
static struct {
	bool on;
	bool stub_open;
	int base;
	unsigned n;
	tj_rc_ent_t e[TJ_RC_N];
	uint64_t fwd, dead, flushed, fails;	/* statistics */
} tjrc;
static bool tj_rc_field(int32_t off, unsigned size);	/* includer: field at base + off may be cached */

static inline void tj_rc_raw_store(const tj_rc_ent_t *e);
static inline void tj_rc_drop(unsigned k) {
	tjrc.e[k] = tjrc.e[--tjrc.n];
}
static inline void tj_rc_store_entry(unsigned k) {	/* emit the deferred store of entry k (it stays, clean) */
	if (!tjrc.e[k].dirty)
		return;
	if (tjrc.stub_open)
		tjrc.fails++, tjb.overflow = true;	/* would be skipped by the slow path: fail the translation */
	tjrc.e[k].dirty = false;
	tjrc.flushed++;
	tj_rc_raw_store(&tjrc.e[k]);
}
/* product forwarding (teak_jit_arm.h): r8/r9 hold shifted_product() for the next instruction; any write to r8/r9,
 * label or call ends it */
static bool tj_pf_avail, tj_pf_use;
static inline void tj_pf_kill(void) { tj_pf_avail = tj_pf_use = false; }
/* host register r is about to be written */
static inline void tj_rc_def(int r) {
	if (r == R8 || r == R9)
		tj_pf_kill();
	if (!tjrc.on)
		return;
	for (unsigned k = 0; k < tjrc.n;) {
		tj_rc_ent_t *e = &tjrc.e[k];
		if (e->reg == r || (e->size == 8 && e->reg + 1 == r)) {
			tj_rc_store_entry(k);
			tj_rc_drop(k);
		} else {
			k++;
		}
	}
}
static inline void tj_rc_flush(void) {
	if (!tjrc.on)
		return;
	for (unsigned k = 0; k < tjrc.n; k++)
		tj_rc_store_entry(k);
}
/* flush and forget (labels, calls) */
static inline void tj_rc_reset(void) {
	tj_rc_flush();
	tjrc.n = 0;
}
static inline bool tj_rc_overlap(const tj_rc_ent_t *e, int32_t off, unsigned size) {
	return e->off < off + (int32_t) size && off < e->off + (int32_t) e->size;
}
/* memory [off, off + size) is read (keep) or written (drop) other than through the cache: dirty overlaps first */
static inline void tj_rc_mem(int32_t off, unsigned size, bool drop) {
	for (unsigned k = 0; k < tjrc.n;) {
		if (tj_rc_overlap(&tjrc.e[k], off, size)) {
			tj_rc_store_entry(k);
			if (drop) {
				tj_rc_drop(k);
				continue;
			}
		}
		k++;
	}
}
static inline int tj_rc_find(int32_t off, unsigned size) {
	for (unsigned k = 0; k < tjrc.n; k++)
		if (tjrc.e[k].off == off && tjrc.e[k].size == size)
			return (int) k;
	return -1;
}
/* el71-native round 8 (EL71_DSP_JIT_DSE): field [off, off + size) is certainly stored again later in the SAME Teak
 * instruction, with no exit and no C fallback in between: its pending (dirty) value is dead, drop it unstored (a
 * write-back forced by a later register reuse would be a dead store).  Exact entries only; a partial overlap with
 * a dirty entry is left alone (the caller's store then handles it as before). */
static bool tj_dse_on = true;
static uint64_t tj_dse_n;
static inline void tj_rc_forget(int32_t off, unsigned size) {
	if (!tjrc.on || !tj_dse_on || tjrc.stub_open)
		return;
	for (unsigned k = 0; k < tjrc.n; k++) {
		tj_rc_ent_t *e = &tjrc.e[k];
		if (e->off == off && e->size == size) {
			if (e->dirty)
				tj_dse_n++;
			tj_rc_drop(k);
			return;
		}
	}
}
static inline void tj_rc_add(int32_t off, unsigned size, int reg, bool dirty, bool exact) {
	if (tjrc.n >= TJ_RC_N) {	/* full: write back and forget the oldest */
		tj_rc_store_entry(0);
		tj_rc_drop(0);
	}
	tjrc.e[tjrc.n++] = (tj_rc_ent_t) { .off = (int16_t) off, .size = (uint8_t) size, .reg = (int8_t) reg,
		.dirty = dirty, .exact = exact };
}

/* ARM modified immediate: returns encoding (rot<<8|imm8) or -1 */
static inline int tj_imm(uint32_t v) {
	for (int r = 0; r < 16; r++) {
		uint32_t x = r ? (v << (2 * r)) | (v >> (32 - 2 * r)) : v;
		if ((x & ~0xFFU) == 0)
			return r << 8 | (int) x;
	}
	return -1;
}

/* data processing, register operand with immediate shift */
static inline bool tj_dp_writes(int op) { return op < DP_TST || op > DP_CMN; }
static inline void tj_dpr_c(int c, int op, int s, int rd, int rn, int rm, int sh, int amount) {
	if (tj_dp_writes(op))
		tj_rc_def(rd);
	tj_w(tj_cc(c) | (uint32_t) op << 21 | (uint32_t) s << 20 | (uint32_t) rn << 16 | (uint32_t) rd << 12 |
		(uint32_t) (amount & 31) << 7 | (uint32_t) sh << 5 | (uint32_t) rm);
}
/* data processing, register operand shifted by register */
static inline void tj_dprr_c(int c, int op, int s, int rd, int rn, int rm, int sh, int rs) {
	if (tj_dp_writes(op))
		tj_rc_def(rd);
	tj_w(tj_cc(c) | (uint32_t) op << 21 | (uint32_t) s << 20 | (uint32_t) rn << 16 | (uint32_t) rd << 12 |
		(uint32_t) rs << 8 | (uint32_t) sh << 5 | 0x10U | (uint32_t) rm);
}
/* data processing, immediate operand (must be encodable) */
static inline void tj_dpi_c(int c, int op, int s, int rd, int rn, uint32_t imm) {
	int e = tj_imm(imm);
	if (e < 0) {
		tjb.overflow = true;	/* caller bug: treated as a failed translation */
		return;
	}
	if (tj_dp_writes(op))
		tj_rc_def(rd);
	tj_w(tj_cc(c) | 1U << 25 | (uint32_t) op << 21 | (uint32_t) s << 20 | (uint32_t) rn << 16 | (uint32_t) rd << 12 |
		(uint32_t) e);
}

#define tj_dpr(op, s, rd, rn, rm)	tj_dpr_c(C_AL, op, s, rd, rn, rm, SH_LSL, 0)
#define tj_dpi(op, s, rd, rn, imm)	tj_dpi_c(C_AL, op, s, rd, rn, imm)

static inline void tj_movw_c(int c, int rd, uint32_t imm16) {
	tj_rc_def(rd);
	tj_w(tj_cc(c) | 0x03000000U | (imm16 >> 12 & 0xFU) << 16 | (uint32_t) rd << 12 | (imm16 & 0xFFFU));
}
static inline void tj_movt_c(int c, int rd, uint32_t imm16) {
	tj_rc_def(rd);
	tj_w(tj_cc(c) | 0x03400000U | (imm16 >> 12 & 0xFU) << 16 | (uint32_t) rd << 12 | (imm16 & 0xFFFU));
}
/* rd = imm, cheapest form */
static inline void tj_mov32_c(int c, int rd, uint32_t v) {
	if (tj_imm(v) >= 0) {
		tj_dpi_c(c, DP_MOV, 0, rd, 0, v);
		return;
	}
	if (tj_imm(~v) >= 0) {
		tj_dpi_c(c, DP_MVN, 0, rd, 0, ~v);
		return;
	}
	tj_movw_c(c, rd, v & 0xFFFFU);
	if (v >> 16)
		tj_movt_c(c, rd, v >> 16);
}
#define tj_mov32(rd, v)	tj_mov32_c(C_AL, rd, v)
static inline void tj_mov(int rd, int rm) { if (rd != rm) tj_dpr(DP_MOV, 0, rd, 0, rm); }
static inline void tj_mov_c(int c, int rd, int rm) { tj_dpr_c(c, DP_MOV, 0, rd, 0, rm, SH_LSL, 0); }

/* rd = rn + imm (any imm; uses rd as scratch only when rd != rn) */
static inline void tj_addi(int rd, int rn, int32_t imm) {
	if (imm == 0) {
		tj_mov(rd, rn);
	} else if (tj_imm((uint32_t) imm) >= 0) {
		tj_dpi(DP_ADD, 0, rd, rn, (uint32_t) imm);
	} else if (tj_imm((uint32_t) -imm) >= 0) {
		tj_dpi(DP_SUB, 0, rd, rn, (uint32_t) -imm);
	} else {
		tj_mov32(R12, (uint32_t) imm);
		tj_dpr(DP_ADD, 0, rd, rn, R12);
	}
}

/* single word/byte load/store, immediate offset (−4095..4095) */
static inline void tj_ldst_raw(int c, bool load, bool byte, int rt, int rn, int32_t off) {
	uint32_t u = off >= 0;
	uint32_t a = (uint32_t) (off >= 0 ? off : -off);
	if (a > 4095) {
		tjb.overflow = true;
		return;
	}
	tj_w(tj_cc(c) | 0x05000000U | u << 23 | (uint32_t) byte << 22 | (uint32_t) load << 20 | (uint32_t) rn << 16 |
		(uint32_t) rt << 12 | a);
}
static inline void tj_rc_access(int c, bool load, unsigned size, bool sign, int rt, int32_t off);
static inline void tj_ldst_c(int c, bool load, bool byte, int rt, int rn, int32_t off) {
	if (tjrc.on && rn == tjrc.base) {
		tj_rc_access(c, load, byte ? 1 : 4, false, rt, off);
		return;
	}
	if (load)
		tj_rc_def(rt);
	tj_ldst_raw(c, load, byte, rt, rn, off);
}
#define tj_ldr(rt, rn, off)	tj_ldst_c(C_AL, true, false, rt, rn, off)
#define tj_str(rt, rn, off)	tj_ldst_c(C_AL, false, false, rt, rn, off)
#define tj_ldrb(rt, rn, off)	tj_ldst_c(C_AL, true, true, rt, rn, off)
#define tj_strb(rt, rn, off)	tj_ldst_c(C_AL, false, true, rt, rn, off)
/* ldr rt, [rn, rm, lsl #sh] */
static inline void tj_ldr_rs(int rt, int rn, int rm, int sh) {
	tj_rc_def(rt);
	tj_w(tj_cc(C_AL) | 0x07900000U | (uint32_t) rn << 16 | (uint32_t) rt << 12 | (uint32_t) sh << 7 | (uint32_t) rm);
}

/* extra load/store: kind bits 7..4 (LDRH/STRH 0xB, LDRSH 0xF (L), LDRD 0xD (!L), STRD 0xF (!L)), imm −255..255 */
static inline void tj_ldsth_raw(int c, bool load, uint32_t sh, int rt, int rn, int32_t off) {
	uint32_t u = off >= 0;
	uint32_t a = (uint32_t) (off >= 0 ? off : -off);
	if (a > 255 && off > 0 && off < 4096 && rt != R12 && rt + 1 != R12) {
		/* far field: base r12 = rn + (off & ~0xFF) (r12 is the emitter's scratch) */
		tj_w(tj_cc(c) | 1U << 25 | (uint32_t) DP_ADD << 21 | (uint32_t) rn << 16 | (uint32_t) R12 << 12 |
			(uint32_t) tj_imm((uint32_t) off & ~0xFFU));
		rn = R12;
		a = (uint32_t) off & 0xFFU;
	}
	if (a > 255) {
		tjb.overflow = true;
		return;
	}
	tj_w(tj_cc(c) | 0x01400000U | u << 23 | (uint32_t) load << 20 | (uint32_t) rn << 16 | (uint32_t) rt << 12 |
		(a >> 4) << 8 | sh << 4 | (a & 0xFU));
}
static inline void tj_ldsth_c(int c, bool load, uint32_t sh, int rt, int rn, int32_t off) {
	bool is_load = load || sh == 0xD;	/* LDRD is encoded with L = 0 */
	unsigned size = sh == 0xB ? 2 : load ? 2 : 8;
	if (tjrc.on && rn == tjrc.base && off >= 0 && off <= 255) {
		tj_rc_access(c, is_load, size, load && sh == 0xF, rt, off);
		return;
	}
	if (tjrc.on && rn == tjrc.base)
		tj_rc_mem(off, size, !is_load);	/* far field (never cached): the base goes through r12 */
	if (off > 255)
		tj_rc_def(R12);
	if (is_load) {
		tj_rc_def(rt);
		if (size == 8)
			tj_rc_def(rt + 1);
	}
	tj_ldsth_raw(c, load, sh, rt, rn, off);
}
#define tj_ldrh(rt, rn, off)	tj_ldsth_c(C_AL, true, 0xB, rt, rn, off)
#define tj_strh(rt, rn, off)	tj_ldsth_c(C_AL, false, 0xB, rt, rn, off)
#define tj_ldrsh(rt, rn, off)	tj_ldsth_c(C_AL, true, 0xF, rt, rn, off)
#define tj_ldrd(rt, rn, off)	tj_ldsth_c(C_AL, false, 0xD, rt, rn, off)
#define tj_strd(rt, rn, off)	tj_ldsth_c(C_AL, false, 0xF, rt, rn, off)
/* register offset forms: [rn, rm] */
static inline void tj_ldsthr(bool load, uint32_t sh, int rt, int rn, int rm) {
	if (load)
		tj_rc_def(rt);
	tj_w(tj_cc(C_AL) | 0x01800000U | (uint32_t) load << 20 | (uint32_t) rn << 16 | (uint32_t) rt << 12 | sh << 4 |
		(uint32_t) rm);
}
#define tj_ldrh_r(rt, rn, rm)	tj_ldsthr(true, 0xB, rt, rn, rm)
#define tj_strh_r(rt, rn, rm)	tj_ldsthr(false, 0xB, rt, rn, rm)

/* multiplies */
static inline void tj_mul(int rd, int rn, int rm) {
	tj_rc_def(rd);
	tj_w(tj_cc(C_AL) | (uint32_t) rd << 16 | (uint32_t) rm << 8 | 0x90U | (uint32_t) rn);
}
static inline void tj_smulbb(int rd, int rn, int rm) {
	tj_rc_def(rd);
	tj_w(tj_cc(C_AL) | 0x01600000U | (uint32_t) rd << 16 | (uint32_t) rm << 8 | 0x80U | (uint32_t) rn);
}
/* bit fields */
static inline void tj_ubfx(int rd, int rn, int lsb, int width) {
	tj_rc_def(rd);
	tj_w(tj_cc(C_AL) | 0x07E00050U | (uint32_t) (width - 1) << 16 | (uint32_t) rd << 12 | (uint32_t) lsb << 7 |
		(uint32_t) rn);
}
static inline void tj_sbfx(int rd, int rn, int lsb, int width) {
	tj_rc_def(rd);
	tj_w(tj_cc(C_AL) | 0x07A00050U | (uint32_t) (width - 1) << 16 | (uint32_t) rd << 12 | (uint32_t) lsb << 7 |
		(uint32_t) rn);
}
static inline void tj_bfi(int rd, int rn, int lsb, int width) {
	tj_rc_def(rd);
	tj_w(tj_cc(C_AL) | 0x07C00010U | (uint32_t) (lsb + width - 1) << 16 | (uint32_t) rd << 12 | (uint32_t) lsb << 7 |
		(uint32_t) rn);
}
static inline void tj_sxth(int rd, int rm) { tj_rc_def(rd); tj_w(tj_cc(C_AL) | 0x06BF0070U | (uint32_t) rd << 12 | (uint32_t) rm); }
static inline void tj_uxtb(int rd, int rm) { tj_rc_def(rd); tj_w(tj_cc(C_AL) | 0x06EF0070U | (uint32_t) rd << 12 | (uint32_t) rm); }
static inline void tj_uxth(int rd, int rm) { tj_rc_def(rd); tj_w(tj_cc(C_AL) | 0x06FF0070U | (uint32_t) rd << 12 | (uint32_t) rm); }
static inline void tj_clz(int rd, int rm) { tj_rc_def(rd); tj_w(tj_cc(C_AL) | 0x016F0F10U | (uint32_t) rd << 12 | (uint32_t) rm); }

/* branches */
static inline uint32_t *tj_b_raw(int c, const uint32_t *target) {
	uint32_t *at = tjb.p;
	int32_t off = target ? (int32_t) (target - (at + 2)) : 0;
	tj_w(tj_cc(c) | 0x0A000000U | ((uint32_t) off & 0xFFFFFFU));
	return at;
}
/* any branch: the cache is written back first (the target may observe the state) */
static inline uint32_t *tj_b_c(int c, const uint32_t *target) {
	tj_rc_flush();
	return tj_b_raw(c, target);
}
/* branch to an out-of-line slow-path stub that returns to tj_rc_resume() */
static inline uint32_t *tj_b_stub(int c) {
	if (tjrc.on)
		tjrc.stub_open = true;
	return tj_b_raw(c, NULL);
}
static inline uint32_t *tj_rc_resume(void) {
	tjrc.stub_open = false;
	return tjb.p;
}
/* a position other code branches to (later or earlier): nothing cached across it */
static inline uint32_t *tj_label(void) {
	tj_pf_kill();
	if (tjrc.on)
		tj_rc_reset();
	return tjb.p;
}
static inline void tj_patch(uint32_t *at, const uint32_t *target) {
	if (tjrc.on && target == tjb.p)	/* a merge point here: write back (on the fall-through path), forget */
		target = tj_label();
	if (at == NULL || at >= tjb.end)
		return;
	int32_t off = (int32_t) (target - (at + 2));
	*at = (*at & 0xFF000000U) | ((uint32_t) off & 0xFFFFFFU);
}
static inline void tj_blx(int rm) { tj_rc_def(RLR); tj_w(tj_cc(C_AL) | 0x012FFF30U | (uint32_t) rm); }
static inline void tj_call(const void *fn) {
	tj_rc_reset();	/* the callee may read / write any field */
	tj_pf_kill();
	tj_mov32(R12, (uint32_t) (uintptr_t) fn);
	tj_blx(R12);
}
static inline void tj_push(uint32_t list) { tj_w(0xE92D0000U | list); }
static inline void tj_pop(uint32_t list) {
	for (int r = 0; r < 16; r++)
		if (list >> r & 1)
			tj_rc_def(r);
	tj_w(0xE8BD0000U | list);
}

/* ---------------------------------------------------------------------------------------------- register cache:
 * loads and stores at [base, #off] (base = tjrc.base, cache on) */
static inline void tj_rc_raw_store(const tj_rc_ent_t *e) {
	switch (e->size) {
		case 1: tj_ldst_raw(C_AL, false, true, e->reg, tjrc.base, e->off); break;
		case 4: tj_ldst_raw(C_AL, false, false, e->reg, tjrc.base, e->off); break;
		case 2: tj_ldsth_raw(C_AL, false, 0xB, e->reg, tjrc.base, e->off); break;
		default: tj_ldsth_raw(C_AL, false, 0xF, e->reg, tjrc.base, e->off); break;
	}
}
static inline void tj_rc_raw_load(int c, unsigned size, bool sign, int rt, int32_t off) {
	switch (size) {
		case 1: tj_ldst_raw(c, true, true, rt, tjrc.base, off); break;
		case 4: tj_ldst_raw(c, true, false, rt, tjrc.base, off); break;
		case 2: tj_ldsth_raw(c, true, sign ? 0xF : 0xB, rt, tjrc.base, off); break;
		default: tj_ldsth_raw(c, false, 0xD, rt, tjrc.base, off); break;
	}
}
static inline void tj_rc_access(int c, bool load, unsigned size, bool sign, int rt, int32_t off) {
	bool cacheable = c == C_AL && tj_rc_field(off, size);
	int k;

	if (!load) {
		if (!cacheable) {	/* conditional / uncached store: memory changes under any overlapping entry */
			tj_rc_mem(off, size, true);
			if (size == 2 || size == 8)
				tj_ldsth_raw(c, false, size == 2 ? 0xB : 0xF, rt, tjrc.base, off);
			else
				tj_ldst_raw(c, false, size == 1, rt, tjrc.base, off);
			return;
		}
		k = tj_rc_find(off, size);
		if (k >= 0) {
			if (tjrc.e[k].dirty)
				tjrc.dead++;	/* overwritten before anything could read it */
			tj_rc_drop((unsigned) k);
		}
		tj_rc_mem(off, size, true);
		tj_rc_add(off, size, rt, true, size >= 4);
		return;
	}
	k = cacheable ? tj_rc_find(off, size) : -1;
	if (k < 0) {
		tj_rc_mem(off, size, false);	/* dirty overlapping entries reach memory first */
		tj_rc_def(rt);
		if (size == 8)
			tj_rc_def(rt + 1);
		tj_rc_raw_load(c, size, sign, rt, off);
		if (cacheable)
			tj_rc_add(off, size, rt, false, !sign);
		return;
	}
	/* forwarded */
	tjrc.fwd++;
	int h = tjrc.e[k].reg;
	bool exact = tjrc.e[k].exact;
	if (rt != h) {	/* rt (and rt + 1) get the value; the entry moves to rt (h is often a scratch soon reused) */
		tj_rc_def(rt);
		if (size == 8)
			tj_rc_def(rt + 1);
		k = tj_rc_find(off, size);	/* tj_rc_def may have reordered the entries */
	} else if (size < 4 && (sign || !exact)) {	/* extended in place: other fields held in h lose their value */
		tj_rc_ent_t keep = tjrc.e[k];
		tj_rc_drop((unsigned) k);
		tj_rc_def(h);
		tj_rc_add(keep.off, keep.size, h, keep.dirty, keep.exact);
		k = tj_rc_find(off, size);
	}
	if (size == 8) {
		if (rt != h) {
			tj_w(tj_cc(C_AL) | (uint32_t) DP_MOV << 21 | (uint32_t) rt << 12 | (uint32_t) h);
			tj_w(tj_cc(C_AL) | (uint32_t) DP_MOV << 21 | (uint32_t) (rt + 1) << 12 | (uint32_t) (h + 1));
		}
	} else if (sign) {
		tj_w(tj_cc(C_AL) | 0x06BF0070U | (uint32_t) rt << 12 | (uint32_t) h);	/* sxth */
	} else if (size == 4 || exact) {
		if (rt != h)
			tj_w(tj_cc(C_AL) | (uint32_t) DP_MOV << 21 | (uint32_t) rt << 12 | (uint32_t) h);
	} else {
		tj_w(tj_cc(C_AL) | (size == 2 ? 0x06FF0070U : 0x06EF0070U) | (uint32_t) rt << 12 | (uint32_t) h);	/* uxth/b */
	}
	if (k >= 0) {
		tjrc.e[k].reg = (int8_t) rt;
		tjrc.e[k].exact = !sign;
	}
}

#endif
