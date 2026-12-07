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
static inline void tj_dpr_c(int c, int op, int s, int rd, int rn, int rm, int sh, int amount) {
	tj_w(tj_cc(c) | (uint32_t) op << 21 | (uint32_t) s << 20 | (uint32_t) rn << 16 | (uint32_t) rd << 12 |
		(uint32_t) (amount & 31) << 7 | (uint32_t) sh << 5 | (uint32_t) rm);
}
/* data processing, register operand shifted by register */
static inline void tj_dprr_c(int c, int op, int s, int rd, int rn, int rm, int sh, int rs) {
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
	tj_w(tj_cc(c) | 1U << 25 | (uint32_t) op << 21 | (uint32_t) s << 20 | (uint32_t) rn << 16 | (uint32_t) rd << 12 |
		(uint32_t) e);
}

#define tj_dpr(op, s, rd, rn, rm)	tj_dpr_c(C_AL, op, s, rd, rn, rm, SH_LSL, 0)
#define tj_dpi(op, s, rd, rn, imm)	tj_dpi_c(C_AL, op, s, rd, rn, imm)

static inline void tj_movw_c(int c, int rd, uint32_t imm16) {
	tj_w(tj_cc(c) | 0x03000000U | (imm16 >> 12 & 0xFU) << 16 | (uint32_t) rd << 12 | (imm16 & 0xFFFU));
}
static inline void tj_movt_c(int c, int rd, uint32_t imm16) {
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
static inline void tj_ldst_c(int c, bool load, bool byte, int rt, int rn, int32_t off) {
	uint32_t u = off >= 0;
	uint32_t a = (uint32_t) (off >= 0 ? off : -off);
	if (a > 4095) {
		tjb.overflow = true;
		return;
	}
	tj_w(tj_cc(c) | 0x05000000U | u << 23 | (uint32_t) byte << 22 | (uint32_t) load << 20 | (uint32_t) rn << 16 |
		(uint32_t) rt << 12 | a);
}
#define tj_ldr(rt, rn, off)	tj_ldst_c(C_AL, true, false, rt, rn, off)
#define tj_str(rt, rn, off)	tj_ldst_c(C_AL, false, false, rt, rn, off)
#define tj_ldrb(rt, rn, off)	tj_ldst_c(C_AL, true, true, rt, rn, off)
#define tj_strb(rt, rn, off)	tj_ldst_c(C_AL, false, true, rt, rn, off)
/* ldr rt, [rn, rm, lsl #sh] */
static inline void tj_ldr_rs(int rt, int rn, int rm, int sh) {
	tj_w(tj_cc(C_AL) | 0x07900000U | (uint32_t) rn << 16 | (uint32_t) rt << 12 | (uint32_t) sh << 7 | (uint32_t) rm);
}

/* extra load/store: kind bits 7..4 (LDRH/STRH 0xB, LDRSH 0xF (L), LDRD 0xD (!L), STRD 0xF (!L)), imm −255..255 */
static inline void tj_ldsth_c(int c, bool load, uint32_t sh, int rt, int rn, int32_t off) {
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
#define tj_ldrh(rt, rn, off)	tj_ldsth_c(C_AL, true, 0xB, rt, rn, off)
#define tj_strh(rt, rn, off)	tj_ldsth_c(C_AL, false, 0xB, rt, rn, off)
#define tj_ldrsh(rt, rn, off)	tj_ldsth_c(C_AL, true, 0xF, rt, rn, off)
#define tj_ldrd(rt, rn, off)	tj_ldsth_c(C_AL, false, 0xD, rt, rn, off)
#define tj_strd(rt, rn, off)	tj_ldsth_c(C_AL, false, 0xF, rt, rn, off)
/* register offset forms: [rn, rm] */
static inline void tj_ldsthr(bool load, uint32_t sh, int rt, int rn, int rm) {
	tj_w(tj_cc(C_AL) | 0x01800000U | (uint32_t) load << 20 | (uint32_t) rn << 16 | (uint32_t) rt << 12 | sh << 4 |
		(uint32_t) rm);
}
#define tj_ldrh_r(rt, rn, rm)	tj_ldsthr(true, 0xB, rt, rn, rm)
#define tj_strh_r(rt, rn, rm)	tj_ldsthr(false, 0xB, rt, rn, rm)

/* multiplies */
static inline void tj_mul(int rd, int rn, int rm) {
	tj_w(tj_cc(C_AL) | (uint32_t) rd << 16 | (uint32_t) rm << 8 | 0x90U | (uint32_t) rn);
}
static inline void tj_smulbb(int rd, int rn, int rm) {
	tj_w(tj_cc(C_AL) | 0x01600000U | (uint32_t) rd << 16 | (uint32_t) rm << 8 | 0x80U | (uint32_t) rn);
}
/* bit fields */
static inline void tj_ubfx(int rd, int rn, int lsb, int width) {
	tj_w(tj_cc(C_AL) | 0x07E00050U | (uint32_t) (width - 1) << 16 | (uint32_t) rd << 12 | (uint32_t) lsb << 7 |
		(uint32_t) rn);
}
static inline void tj_sbfx(int rd, int rn, int lsb, int width) {
	tj_w(tj_cc(C_AL) | 0x07A00050U | (uint32_t) (width - 1) << 16 | (uint32_t) rd << 12 | (uint32_t) lsb << 7 |
		(uint32_t) rn);
}
static inline void tj_bfi(int rd, int rn, int lsb, int width) {
	tj_w(tj_cc(C_AL) | 0x07C00010U | (uint32_t) (lsb + width - 1) << 16 | (uint32_t) rd << 12 | (uint32_t) lsb << 7 |
		(uint32_t) rn);
}
static inline void tj_sxth(int rd, int rm) { tj_w(tj_cc(C_AL) | 0x06BF0070U | (uint32_t) rd << 12 | (uint32_t) rm); }
static inline void tj_uxth(int rd, int rm) { tj_w(tj_cc(C_AL) | 0x06FF0070U | (uint32_t) rd << 12 | (uint32_t) rm); }
static inline void tj_clz(int rd, int rm) { tj_w(tj_cc(C_AL) | 0x016F0F10U | (uint32_t) rd << 12 | (uint32_t) rm); }

/* branches */
static inline uint32_t *tj_b_c(int c, const uint32_t *target) {
	uint32_t *at = tjb.p;
	int32_t off = target ? (int32_t) (target - (at + 2)) : 0;
	tj_w(tj_cc(c) | 0x0A000000U | ((uint32_t) off & 0xFFFFFFU));
	return at;
}
static inline void tj_patch(uint32_t *at, const uint32_t *target) {
	if (at == NULL || at >= tjb.end)
		return;
	int32_t off = (int32_t) (target - (at + 2));
	*at = (*at & 0xFF000000U) | ((uint32_t) off & 0xFFFFFFU);
}
static inline void tj_blx(int rm) { tj_w(tj_cc(C_AL) | 0x012FFF30U | (uint32_t) rm); }
static inline void tj_call(const void *fn) {
	tj_mov32(R12, (uint32_t) (uintptr_t) fn);
	tj_blx(R12);
}
static inline void tj_push(uint32_t list) { tj_w(0xE92D0000U | list); }
static inline void tj_pop(uint32_t list) { tj_w(0xE8BD0000U | list); }

#endif
