/* teak_interp.c — plain-C interpreter for the PMB887x TeakLite DSP core (el71-native --dsp=lle).
 *
 * Implements the tcg.h API (teak_tcg_*) of pmb887x-emu without QEMU TCG: the semantics are transliterated from
 * pmb887x-emu-web qemu 133f91266b hw/arm/pmb887x/dsp/tcg.c (GPL-2.0-or-later): the C helpers are copied nearly
 * verbatim, every tcg_emit_* generator became the C function that does what the generated code does, and block
 * decoding (tcg_decode_block), the per-block epilogue (HELPER(teak_tcg_chain)) and the slice runner keep the JIT's
 * block boundaries, so interrupts are sampled and peripherals are clocked at the same points as in the JIT.
 * Not ported: the TB cache / chaining / batching (pure speed-ups, the epilogue runs after every block here), the
 * precompiler (teak_tcg_precompile_entry returns 0) and the hand-written GSM correlator kernels.
 * Speed: decoded instructions are cached per program word (lazily allocated 256-word pages). */
#include "dsp_compat.h"
#include "core.h"
#include "tcg.h"

#define TEAK_TCG_MAX_BLOCK_INSTRUCTIONS	64
#define TEAK_ACCUMULATOR_BITS	36
#define TEAK_ACCUMULATOR_SIGN_BIT	(TEAK_ACCUMULATOR_BITS - 1)
#define TEAK_ACCUMULATOR_HOST_SHIFT	(64 - TEAK_ACCUMULATOR_BITS)
#define TEAK_ACCUMULATOR_MASK	0xFFFFFFFFFULL
#define TEAK_ACCUMULATOR_MAX	0x7FFFFFFFFULL
#define TEAK_ACCUMULATOR_SIGN	0x800000000ULL
#define TEAK_ST1_RESERVED_READ_BITS	0x0300U
#define TEAK_ST2_RESERVED_READ_BITS	0x1000U
#define TEAK_BANK_CFGI	BIT(0)
#define TEAK_BANK_R4	BIT(1)
#define TEAK_BANK_R1	BIT(2)
#define TEAK_BANK_R0	BIT(3)
#define TEAK_INTERRUPT_NMI	3

static const uint16_t teak_interrupt_vectors[] = { 0x0006, 0x000E, 0x0016, 0x0004 };

/* ------------------------------------------------------------------------------------------------ context */
typedef struct ix_t {
	teak_tcg_core_t *core;
	teak_state_t *s;
	uint32_t pc;        /* address of the executing instruction (memory pc for helpers) */
	uint32_t cycle;     /* index of the instruction in its block */
	uint32_t access;    /* data access number inside the instruction */
} ix_t;

static inline __attribute__((always_inline)) int64_t sx36(uint64_t value) {
	return (int64_t) (value << TEAK_ACCUMULATOR_HOST_SHIFT) >> TEAK_ACCUMULATOR_HOST_SHIFT;
}

static inline __attribute__((always_inline)) uint64_t ext16s(uint32_t v) { return (uint64_t) (int64_t) (int16_t) v; }

/* tcg_emit_accumulator_value_flags on a raw 64-bit value */
static inline __attribute__((always_inline)) void flags64(teak_state_t *s, uint64_t v) {
	uint8_t fe = v != (uint64_t) (int64_t) (int32_t) v;
	uint32_t bits = (uint32_t) (v >> 30) & 3U;
	s->fz = v == 0;
	s->fm = (v >> TEAK_ACCUMULATOR_SIGN_BIT) & 1U;
	s->fe = fe;
	s->fn = ((((bits >> 1) ^ bits) & 1U) & !fe) | s->fz;
}

/* ------------------------------------------------------------------------------------------------ el71-native JIT hooks
 * teak_jit_arm.h (included at the end) translates blocks to ARM code.  Shared here: program page generations (bumped by
 * every invalidation) and the diff-mode access log (EL71_DSP_JIT=diff: interpreter run recorded, JIT run replayed). */
#ifndef TEAK_JIT_DEFAULT
#define TEAK_JIT_DEFAULT 1	/* --dsp=lle runs translated code unless EL71_DSP_JIT=0 */
#endif
enum { TJ_PHASE_OFF, TJ_PHASE_REC, TJ_PHASE_REPLAY };
enum { TJ_LOG_RAMW, TJ_LOG_MMIOR, TJ_LOG_MMIOW, TJ_LOG_REQ };
typedef struct tj_log_t {
	uint8_t kind;
	uint16_t address, value, old_value;
} tj_log_t;
#define TJ_LOG_MAX 8192
static int tj_phase;
static tj_log_t tj_log[2][TJ_LOG_MAX];
static unsigned tj_log_n[2], tj_replay_pos, tj_replay_req_pos;
static bool tj_log_bad;
static uint32_t tj_pgen[256];
static uint32_t tj_ggen = 1;

static uint32_t tj_epoch = 1;	/* bumped whenever a translation may become invalid: chained links check it */
static uint32_t tj_pepoch = 1;	/* el71-native: bumped by program page invalidations (only links into them are cut) */
static void tj_invalidate_page(uint32_t address) {
	tj_pgen[(address & 0xFFFFU) >> 8]++;
	tj_pepoch++;
}
static void tj_invalidate_all(void) {
	tj_ggen++;
	tj_epoch++;
}
static void tj_log_add(uint8_t kind, uint32_t address, uint16_t value, uint16_t old_value) {
	int w = tj_phase == TJ_PHASE_REPLAY;
	if (tj_log_n[w] < TJ_LOG_MAX)
		tj_log[w][tj_log_n[w]++] = (tj_log_t) { kind, (uint16_t) address, value, old_value };
	else
		tj_log_bad = true;
}
static uint16_t tj_hook_mmio_read(teak_tcg_core_t *core, uint32_t address) {
	uint16_t v;
	if (tj_phase == TJ_PHASE_REC) {
		v = teak_data_read(core, address);
		tj_log_add(TJ_LOG_MMIOR, address, v, 0);
		return v;
	}
	while (tj_replay_pos < tj_log_n[0] && tj_log[0][tj_replay_pos].kind != TJ_LOG_MMIOR)
		tj_replay_pos++;
	if (tj_replay_pos >= tj_log_n[0] || tj_log[0][tj_replay_pos].address != (uint16_t) address) {
		tj_log_bad = true;
		return 0;
	}
	return tj_log[0][tj_replay_pos++].value;
}
/* true: the write must not be performed (replay) */
static bool tj_hook_mmio_write(uint32_t address, uint16_t value) {
	tj_log_add(TJ_LOG_MMIOW, address, value, 0);
	return tj_phase == TJ_PHASE_REPLAY;
}
static inline bool tj_requests(teak_state_t *s) {
	bool r = qatomic_read(&s->exit_request) != 0 || qatomic_read(&s->interrupt_request) != 0;
	if (__builtin_expect(tj_phase != TJ_PHASE_OFF, 0)) {
		if (tj_phase == TJ_PHASE_REC) {
			tj_log_add(TJ_LOG_REQ, 0, r, 0);
		} else {
			while (tj_replay_req_pos < tj_log_n[0] && tj_log[0][tj_replay_req_pos].kind != TJ_LOG_REQ)
				tj_replay_req_pos++;
			if (tj_replay_req_pos >= tj_log_n[0]) {
				tj_log_bad = true;
				return r;
			}
			r = tj_log[0][tj_replay_req_pos++].value != 0;
		}
	}
	return r;
}

/* ------------------------------------------------------------------------------------------------ helpers (tcg.c 415..1340) */
static uint16_t tcg_pack_shadow_st0(const teak_state_t *state) {
	uint16_t limit = state->flm | state->fvl;
	uint16_t shadow = state->sat | (state->interrupt_mask & 3U) << 2 | state->fr << 4 | limit << 5;
	shadow |= state->fe << 6 | state->fc0 << 7 | state->fv << 8;
	shadow |= state->fn << 9 | state->fm << 10 | state->fz << 11;
	return shadow;
}

static uint16_t tcg_pack_shadow_st1(const teak_state_t *state) {
	return state->product_shift << 10;
}

static uint16_t tcg_pack_shadow_st2(const teak_state_t *state) {
	return state->modulo_enable | (state->interrupt_mask & 4U) << 4 | state->s << 7;
}

static void tcg_restore_shadow_registers(teak_state_t *state) {
	uint8_t limit = state->shadow_st0 >> 5 & 1U;
	state->sat = state->shadow_st0 & 1U;
	state->interrupt_mask = state->shadow_st0 >> 2 & 3U;
	state->interrupt_mask |= state->shadow_st2 >> 4 & 4U;
	state->fr = state->shadow_st0 >> 4 & 1U;
	state->flm = limit;
	state->fvl = limit;
	state->fe = state->shadow_st0 >> 6 & 1U;
	state->fc0 = state->shadow_st0 >> 7 & 1U;
	state->fv = state->shadow_st0 >> 8 & 1U;
	state->fn = state->shadow_st0 >> 9 & 1U;
	state->fm = state->shadow_st0 >> 10 & 1U;
	state->fz = state->shadow_st0 >> 11 & 1U;
	state->product_shift = state->shadow_st1 >> 10 & 3U;
	bool modulo_same = state->modulo_enable == (state->shadow_st2 & 0x3FU);	/* el71-native */
	state->modulo_enable = state->shadow_st2 & 0x3FU;
	state->s = state->shadow_st2 >> 7 & 1U;
	if (!modulo_same)
		teak_update_modulo_steps(state);
}

static void tcg_swap_context_registers(teak_state_t *state) {
	uint64_t accumulator = state->a[1];
	uint8_t page = state->page;
	state->a[1] = state->b[1];
	state->b[1] = accumulator;
	state->page = state->alternate_page;
	state->alternate_page = page;
}

static void tcg_set_accumulator_value_flags(teak_state_t *state, uint64_t value) {
	uint64_t canonical = value & TEAK_ACCUMULATOR_MASK;
	uint64_t signed32 = (uint64_t) (int64_t) (int32_t) canonical & TEAK_ACCUMULATOR_MASK;
	uint8_t bit31 = canonical >> 31 & 1U;
	uint8_t bit30 = canonical >> 30 & 1U;

	state->fz = canonical == 0;
	state->fm = canonical >> TEAK_ACCUMULATOR_SIGN_BIT & 1U;
	state->fe = canonical != signed32;
	state->fn = state->fz || (!state->fe && bit31 != bit30);
}

static inline __attribute__((always_inline)) uint64_t *tcg_accumulator(teak_state_t *state, uint8_t accumulator) {
	uint64_t *bank = accumulator < 2 ? state->b : state->a;
	return &bank[accumulator & 1U];
}

static inline __attribute__((always_inline)) int64_t tcg_data_bus_saturate(teak_state_t *state, uint64_t value) {
	int64_t signed_value = sx36(value);
	bool representable = signed_value >= INT32_MIN && signed_value <= INT32_MAX;
	if (state->sat || representable)
		return signed_value;
	state->flm = 1;
	return signed_value < 0 ? INT32_MIN : INT32_MAX;
}

static void tcg_set_accumulator_extension(uint64_t *accumulator, uint16_t extension) {
	uint64_t value = *accumulator & UINT32_MAX;
	value |= (uint64_t) (extension & 0xFU) << 32;
	*accumulator = (uint64_t) sx36(value);
}

static uint16_t tcg_pack_st0(const teak_state_t *state) {
	uint16_t limit = state->flm | state->fvl;
	uint16_t value = state->sat | state->ie << 1 | (state->interrupt_mask & 3U) << 2 | state->fr << 4;
	value |= limit << 5 | state->fe << 6 | state->fc0 << 7 | state->fv << 8;
	value |= state->fn << 9 | state->fm << 10 | state->fz << 11;
	value |= (state->a[0] >> 32 & 0xFU) << 12;
	return value;
}

static uint16_t tcg_pack_st1(const teak_state_t *state) {
	return TEAK_ST1_RESERVED_READ_BITS | state->page | state->product_shift << 10 |
		(state->a[1] >> 32 & 0xFU) << 12;
}

static uint32_t tcg_pending_interrupts(const teak_state_t *state) {
	return qatomic_read(&state->pending_interrupts) | qatomic_read(&state->interrupt_lines);
}

static uint16_t tcg_pack_st2(const teak_state_t *state) {
	uint16_t value = TEAK_ST2_RESERVED_READ_BITS | state->modulo_enable |
		(state->interrupt_mask & 4U) << 4 | state->s << 7;
	uint32_t pending = tcg_pending_interrupts(state);
	value |= state->ou[0] << 8 | state->ou[1] << 9 | state->iu[0] << 10 | state->iu[1] << 11;
	value |= (pending >> 2 & 1U) << 13;
	value |= (pending & 1U) << 14;
	value |= (pending >> 1 & 1U) << 15;
	return value;
}

static uint16_t tcg_pack_icr(const teak_state_t *state) {
	return 0xFF00U | state->nonmaskable_context | state->interrupt_context << 1 | state->lp << 4 | state->bcn << 5;
}

static void tcg_unpack_st0(teak_state_t *state, uint16_t value) {
	uint8_t limit = value >> 5 & 1U;
	uint8_t interrupt_mask = state->interrupt_mask & 4U;
	state->sat = value & 1U;
	state->ie = value >> 1 & 1U;
	interrupt_mask |= value >> 2 & 3U;
	state->interrupt_mask = interrupt_mask;
	state->fr = value >> 4 & 1U;
	state->flm = limit;
	state->fvl = limit;
	state->fe = value >> 6 & 1U;
	state->fc0 = value >> 7 & 1U;
	state->fv = value >> 8 & 1U;
	state->fn = value >> 9 & 1U;
	state->fm = value >> 10 & 1U;
	state->fz = value >> 11 & 1U;
	tcg_set_accumulator_extension(&state->a[0], value >> 12);
}

static void tcg_unpack_st1(teak_state_t *state, uint16_t value) {
	state->page = value;
	state->product_shift = value >> 10 & 3U;
	tcg_set_accumulator_extension(&state->a[1], value >> 12);
}

static void tcg_unpack_st2(teak_state_t *state, uint16_t value) {
	uint8_t interrupt_mask = state->interrupt_mask & 3U;
	bool modulo_same = state->modulo_enable == (value & 0x3FU);	/* el71-native: st2 pop/restore in interrupts */
	state->modulo_enable = value & 0x3FU;
	interrupt_mask |= value >> 4 & 4U;
	state->interrupt_mask = interrupt_mask;
	state->s = value >> 7 & 1U;
	state->ou[0] = value >> 8 & 1U;
	state->ou[1] = value >> 9 & 1U;
	if (!modulo_same)
		teak_update_modulo_steps(state);
}

static void tcg_unpack_icr(teak_state_t *state, uint16_t value) {
	state->nonmaskable_context = value & 1U;
	state->interrupt_context = value >> 1 & 7U;
	if ((value & 0x10U) != 0) {
		state->lp = 0;
		state->bcn = 0;
	}
}

static uint16_t tcg_read_special_register(const teak_state_t *state, teak_special_register_t special_register) {
	switch (special_register) {
		case TEAK_SPECIAL_REPC:
			return state->repc;
		case TEAK_SPECIAL_DVM:
			return state->dvm;
		case TEAK_SPECIAL_ICR:
			return tcg_pack_icr(state);
		case TEAK_SPECIAL_X0:
			return state->x[0];
		case TEAK_SPECIAL_MIXP:
			return state->mixp;
	}
	g_assert_not_reached();
}

static void tcg_write_special_register(teak_state_t *state, teak_special_register_t special_register, uint16_t value) {
	switch (special_register) {
		case TEAK_SPECIAL_REPC:
			state->repc = value;
			return;
		case TEAK_SPECIAL_DVM:
			state->dvm = value;
			return;
		case TEAK_SPECIAL_ICR:
			tcg_unpack_icr(state, value);
			return;
		case TEAK_SPECIAL_X0:
			state->x[0] = value;
			return;
		case TEAK_SPECIAL_MIXP:
			state->mixp = value;
			return;
	}
	g_assert_not_reached();
}

static void tcg_context_store(teak_state_t *state) {
	state->shadow_st0 = tcg_pack_shadow_st0(state);
	state->shadow_st1 = tcg_pack_shadow_st1(state);
	state->shadow_st2 = tcg_pack_shadow_st2(state);
	tcg_swap_context_registers(state);
	tcg_set_accumulator_value_flags(state, state->a[1]);
}

static void tcg_context_restore(teak_state_t *state) {
	tcg_restore_shadow_registers(state);
	tcg_swap_context_registers(state);
}

void teak_tcg_request_interrupt(teak_tcg_core_t *core, uint8_t interrupt) {
	g_assert(interrupt <= TEAK_INTERRUPT_NMI);

	qatomic_or(&core->state.pending_interrupts, BIT(interrupt));
	qatomic_set(&core->state.interrupt_request, 1);
}

void teak_tcg_set_interrupt(teak_tcg_core_t *core, uint8_t interrupt, bool level) {
	g_assert(interrupt < TEAK_INTERRUPT_NMI);

	if (level) {
		qatomic_or(&core->state.pending_interrupts, BIT(interrupt));
		qatomic_set(&core->state.interrupt_request, 1);
	} else {
		qatomic_and(&core->state.pending_interrupts, (uint8_t) ~BIT(interrupt));
	}
}

void teak_tcg_update_irq_lines(teak_tcg_core_t *core, uint8_t lines) {
	lines &= 7U;
	qatomic_set(&core->state.interrupt_lines, lines);
	if (lines != 0)
		qatomic_set(&core->state.interrupt_request, 1);
}

void teak_tcg_request_exit(teak_tcg_core_t *core) {
	qatomic_set(&core->state.exit_request, 1);
}

void teak_tcg_set_program_context(teak_tcg_core_t *core, uint32_t context) {
	core->program_context = context;
}

uint64_t teak_interrupts_taken[4];	/* el71-native stats: interrupts entered (0..2 maskable, 3 NMI) */
bool teak_tcg_service_interrupt(teak_tcg_core_t *core) {
	teak_state_t *state = &core->state;
	uint32_t pending;
	uint8_t interrupt;
	bool context_switch;

	if (state->trap_active || state->nmi_active)
		return false;
	if (state->fetch_split_pending)
		return false;
	pending = tcg_pending_interrupts(state);
	if ((pending & BIT(TEAK_INTERRUPT_NMI)) != 0) {
		interrupt = TEAK_INTERRUPT_NMI;
		context_switch = state->nonmaskable_context;
		state->nmi_active = 1;
	} else {
		pending &= state->interrupt_mask;
		pending &= 7;
		if (!state->ie || pending == 0)
			return false;
		interrupt = (uint8_t) ctz32(pending);
		teak_interrupts_taken[interrupt & 3]++;
		context_switch = (state->interrupt_context & BIT(interrupt)) != 0;
		qatomic_set(&state->maskable_interrupt_active, 1);
		state->ie = 0;
	}

	if (state->repeat_active) {
		state->suspended_repeat_pc = state->pc;
		state->suspended_repc = state->repc;
		state->repeat_suspended = 1;
		state->repeat_active = 0;
	}

	qatomic_and(&state->pending_interrupts, (uint8_t) ~BIT(interrupt));
	state->sp--;
	teak_data_write(core, state->sp, (uint16_t) state->pc);
	if (context_switch)
		tcg_context_store(state);
	state->pc = teak_interrupt_vectors[interrupt];
	state->exit_reason = TEAK_EXIT_INTERRUPT;
	return true;
}

static uint16_t tcg_read_register(teak_tcg_core_t *core, teak_state_t *state, uint8_t register_code) {
	uint64_t accumulator;

	if (register_code < 6)
		return state->r[register_code];
	if (register_code == 6)
		return state->r[7];
	if (register_code == 7)
		return state->y[0];

	switch (register_code) {
		case 8:
			return tcg_pack_st0(state);
		case 9:
			return tcg_pack_st1(state);
		case 10:
			return tcg_pack_st2(state);
		case 11:
			/* ph is write-only (TeakLite 4.41, 4.2.2 d); reading REG p yields a1[15:0]. */
			return state->a[1];
		case 12:
			return state->pc;
		case 13:
			return state->sp;
		case 14:
			return state->stepi | state->modi << 7;
		case 15:
			return state->stepj | state->modj << 7;
		case 20:
		case 21:
		case 22:
		case 23:
			if (core->memory.external.read == NULL)
				return 0;
			return core->memory.external.read(core->memory.external.opaque, register_code - 20);
		case 24:
		case 25:
			return state->a[register_code & 1U];
		case 30:
			if (state->lp)
				return state->block_repeat_lc[teak_block_repeat_slot(state->bcn)];
			return state->block_repeat_lc[0];
		case 31:
			return state->shift_value;
	}

	if (register_code >= 16 && register_code <= 19) {
		accumulator = state->b[register_code & 1U];
		return register_code < 18 ? accumulator >> 16 : accumulator;
	}

	g_assert(register_code >= 26 && register_code <= 29);
	accumulator = state->a[register_code & 1U];
	return register_code < 28 ? accumulator : accumulator >> 16;
}

static void tcg_write_accumulator_half(uint64_t *accumulator, uint16_t value, bool high) {
	uint64_t canonical = *accumulator & TEAK_ACCUMULATOR_MASK;
	if (high) {
		canonical &= ~0xFFFF0000ULL;
		canonical |= (uint64_t) value << 16;
	} else {
		canonical &= ~0xFFFFULL;
		canonical |= value;
	}
	*accumulator = (uint64_t) sx36(canonical);
}

static void tcg_write_register(teak_tcg_core_t *core, teak_state_t *state, uint8_t register_code, uint16_t value) {
	if (register_code < 6) {
		state->r[register_code] = value;
		return;
	}
	if (register_code == 6) {
		state->r[7] = value;
		return;
	}
	if (register_code == 7) {
		state->y[0] = value;
		return;
	}

	switch (register_code) {
		case 8:
			tcg_unpack_st0(state, value);
			return;
		case 9:
			tcg_unpack_st1(state, value);
			return;
		case 10:
			tcg_unpack_st2(state, value);
			return;
		case 11:
			state->product_extension[0] = value >> 15;
			state->p[0] = (state->p[0] & 0xFFFFU) | (uint32_t) value << 16;
			return;
		case 12:
			g_assert_not_reached();
		case 13:
			state->sp = value;
			return;
		case 14:
			state->stepi = value & 0x7FU;
			state->modi = value >> 7;
			teak_update_modulo_steps_group(state, false);
			return;
		case 15:
			state->stepj = value & 0x7FU;
			state->modj = value >> 7;
			teak_update_modulo_steps_group(state, true);
			return;
		case 20:
		case 21:
		case 22:
		case 23:
			if (core->memory.external.write != NULL)
				core->memory.external.write(core->memory.external.opaque, register_code - 20, value);
			return;
		case 30:
			if (state->lp) {
				state->block_repeat_lc[teak_block_repeat_slot(state->bcn)] = value;
			} else {
				state->block_repeat_lc[0] = value;
			}
			return;
		case 31:
			state->shift_value = value;
			return;
	}
	if (register_code == 24 || register_code == 25) {
		state->a[register_code & 1U] = (int16_t) value;
		tcg_set_accumulator_value_flags(state, state->a[register_code & 1U]);
		return;
	}

	if (register_code >= 16 && register_code <= 19) {
		tcg_write_accumulator_half(&state->b[register_code & 1U], value, register_code < 18);
		return;
	}

	g_assert(register_code >= 26 && register_code <= 29);
	tcg_write_accumulator_half(&state->a[register_code & 1U], value, register_code >= 28);
}

static void tcg_mov_write_register(teak_tcg_core_t *core, teak_state_t *state, uint8_t register_code, uint16_t value) {
	uint64_t *accumulator;
	bool high;

	if (register_code >= 16 && register_code <= 19) {
		accumulator = &state->b[register_code & 1U];
		high = register_code < 18;
	} else if (register_code >= 26 && register_code <= 29) {
		accumulator = &state->a[register_code & 1U];
		high = register_code >= 28;
	} else {
		tcg_write_register(core, state, register_code, value);
		return;
	}

	if (high) {
		*accumulator = (uint64_t) (int64_t) (int32_t) ((uint32_t) value << 16);
	} else {
		*accumulator = value;
	}
	flags64(state, *accumulator);
}

static uint16_t tcg_mov_read_register(teak_tcg_core_t *core, teak_state_t *state, uint8_t register_code) {
	uint64_t accumulator;
	bool high;

	if (register_code >= 16 && register_code <= 19) {
		accumulator = state->b[register_code & 1U];
		high = register_code < 18;
	} else if (register_code >= 26 && register_code <= 29) {
		accumulator = state->a[register_code & 1U];
		high = register_code >= 28;
	} else {
		return tcg_read_register(core, state, register_code);
	}

	accumulator = tcg_data_bus_saturate(state, accumulator);
	return high ? accumulator >> 16 : accumulator;
}

static bool tcg_alb_modifies_operand(teak_alb_operation_t operation) {
	return operation <= TEAK_ALB_ADDV || operation == TEAK_ALB_SUBV;
}

static uint16_t tcg_alb_result(teak_state_t *state, teak_alb_operation_t operation, uint16_t value, uint16_t mask) {
	uint32_t wide_result;
	uint16_t result;

	switch (operation) {
		case TEAK_ALB_SET:
			result = value | mask;
			break;
		case TEAK_ALB_RST:
			result = value & ~mask;
			break;
		case TEAK_ALB_CHNG:
			result = value ^ mask;
			break;
		case TEAK_ALB_ADDV:
			wide_result = (uint32_t) value + mask;
			result = wide_result;
			state->fc0 = wide_result >> 16;
			break;
		case TEAK_ALB_TST0:
			state->fz = (value & mask) == 0;
			return value;
		case TEAK_ALB_TST1:
			state->fz = (value & mask) == mask;
			return value;
		case TEAK_ALB_CMPV:
		case TEAK_ALB_SUBV:
			wide_result = (uint32_t) value - mask;
			result = wide_result;
			state->fc0 = wide_result >> 16 != 0;
			break;
		default:
			g_assert_not_reached();
	}
	state->fz = result == 0;
	state->fm = result >> 15;
	return result;
}

/* ------------------------------------------------------------------------------------------------ data bus */
static void tcg_synchronize_data_access(teak_tcg_core_t *core, uint32_t address, uint32_t cycle_offset, uint32_t access) {
	if (address - core->memory.cycle_sensitive_base >= core->memory.cycle_sensitive_size)
		return;

	uint32_t cycle = core->last_block_cycles + cycle_offset + core->batch_iterations * core->batch_block_cycles;
	bool same_block = core->synchronization_valid && core->synchronization_block_start == core->last_block_cycles;
	uint32_t cycles;

	if (!same_block) {
		cycles = cycle > core->advanced_cycles ? cycle - core->advanced_cycles : 0;
	} else if (cycle > core->synchronization_cycle) {
		cycles = cycle - core->synchronization_cycle;
	} else if (access > core->synchronization_access) {
		cycles = 0;
	} else {
		cycles = 1;
	}
	core->advanced_cycles += cycles;
	core->synchronization_cycle = cycle;
	core->synchronization_block_start = core->last_block_cycles;
	core->synchronization_access = access;
	core->synchronization_valid = true;
	if (cycles != 0 && tj_phase != TJ_PHASE_REPLAY)
		core->memory.advance_cycles(core->memory.cycle_opaque, cycles);
}

static void tcg_add_data_wait_cycles(teak_tcg_core_t *core, uint32_t address) {
	if (address - core->memory.wait_state_base >= core->memory.wait_state_size)
		return;
	core->wait_cycles += core->memory.wait_state_cycles;
	core->batch_cycles_remaining -= MIN(core->batch_cycles_remaining, core->memory.wait_state_cycles);
}

static inline uint16_t dread_space(ix_t *x, uint32_t address, teak_data_space_t space) {
	uint32_t access = x->access++;
	const uint16_t *page;

	address &= 0xFFFFU;
	page = x->core->data_map.read_pages[space][address >> TEAK_DATA_PAGE_SHIFT];
	if (page != NULL)
		return page[address & (TEAK_DATA_PAGE_WORDS - 1)];
	x->s->trace_pc = x->pc;
	tcg_synchronize_data_access(x->core, address, x->cycle, access);
	tcg_add_data_wait_cycles(x->core, address);
	if (__builtin_expect(tj_phase != TJ_PHASE_OFF, 0))
		return tj_hook_mmio_read(x->core, address);
	if (x->core->memory.wait_state_host != NULL && address - x->core->memory.wait_state_base <
		x->core->memory.wait_state_size)	/* el71-native: shared RAM, as dsp_runtime_data_read reads it */
		return qatomic_read(&x->core->memory.wait_state_host[address - x->core->memory.wait_state_base]);
	return teak_data_read(x->core, address);
}

static inline uint16_t dread(ix_t *x, uint32_t address) {
	return dread_space(x, address, TEAK_DATA_SPACE_ALL);
}

uint32_t teak_watch_addr = 0xFFFFFFFFU;	/* el71-native debug (EL71_DSP_WATCH=hex, interpreter only): log writes */
static inline void dwrite(ix_t *x, uint32_t address, uint16_t value) {
	uint32_t access = x->access++;
	uint16_t *page;

	address &= 0xFFFFU;
	if (__builtin_expect(address == teak_watch_addr, 0))
		fprintf(stderr, "dsp-watch: [%04x] <- %04x at pc %04x ctx %x sp %04x r0 %04x\n", address, value, x->pc,
			x->core->program_context, x->s->sp, x->s->r[0]);
	page = x->core->data_map.write_pages[address >> TEAK_DATA_PAGE_SHIFT];
	if (page != NULL) {
		if (__builtin_expect(tj_phase != TJ_PHASE_OFF, 0))
			tj_log_add(TJ_LOG_RAMW, address, value, page[address & (TEAK_DATA_PAGE_WORDS - 1)]);
		page[address & (TEAK_DATA_PAGE_WORDS - 1)] = value;
		return;
	}
	x->s->trace_pc = x->pc;
	tcg_synchronize_data_access(x->core, address, x->cycle, access);
	tcg_add_data_wait_cycles(x->core, address);
	if (__builtin_expect(tj_phase != TJ_PHASE_OFF, 0) && tj_hook_mmio_write(address, value))
		return;
	teak_data_write(x->core, address, value);
}

static bool tcg_mapped_data_read(teak_tcg_core_t *core, uint32_t address, uint16_t *value) {
	const uint16_t *page = core->data_map.read_pages[TEAK_DATA_SPACE_ALL][address / TEAK_DATA_PAGE_WORDS];

	if (page == NULL)
		return false;
	*value = qatomic_read(&page[address % TEAK_DATA_PAGE_WORDS]);
	return true;
}

static bool tcg_mapped_data_write(teak_tcg_core_t *core, uint32_t address, uint16_t value) {
	uint16_t *page = core->data_map.write_pages[address / TEAK_DATA_PAGE_WORDS];

	if (page == NULL)
		return false;
	qatomic_set(&page[address % TEAK_DATA_PAGE_WORDS], value);
	return true;
}

/* HELPER(teak_tcg_alb_memory) */
static void alb_memory(ix_t *x, uint32_t address, uint16_t mask, teak_alb_operation_t op) {
	teak_tcg_core_t *core = x->core;
	uint32_t access = x->access++;
	uint16_t value;
	uint16_t result;

	address &= 0xFFFFU;
	if (!tcg_mapped_data_read(core, address, &value)) {
		x->s->trace_pc = x->pc;
		tcg_synchronize_data_access(core, address, x->cycle, access);
		value = tj_phase != TJ_PHASE_OFF ? tj_hook_mmio_read(core, address) : teak_data_read(core, address);
	}
	result = tcg_alb_result(x->s, op, value, mask);
	if (__builtin_expect(address == teak_watch_addr, 0) && tcg_alb_modifies_operand(op))
		fprintf(stderr, "dsp-watch: [%04x] <- %04x (alb %u, was %04x) at pc %04x ctx %x sp %04x\n", address, result, op,
			value, x->pc, core->program_context, x->s->sp);
	if (tcg_alb_modifies_operand(op)) {
		if (tj_phase != TJ_PHASE_OFF && core->data_map.write_pages[address / TEAK_DATA_PAGE_WORDS] != NULL)
			tj_log_add(TJ_LOG_RAMW, address, result,
				core->data_map.write_pages[address / TEAK_DATA_PAGE_WORDS][address % TEAK_DATA_PAGE_WORDS]);
		if (!tcg_mapped_data_write(core, address, result) &&
			!(tj_phase != TJ_PHASE_OFF && tj_hook_mmio_write(address, result)))
			teak_data_write(core, address, result);
	}
}

/* ------------------------------------------------------------------------------------------------ decode cache */
#define IC_PAGE_SHIFT	8
#define IC_PAGE_WORDS	(1U << IC_PAGE_SHIFT)
#define IC_PAGES	(0x10000U >> IC_PAGE_SHIFT)

typedef struct ic_page_t {
	uint32_t gen[IC_PAGE_WORDS];
	uint32_t ctx[IC_PAGE_WORDS];
	teak_insn_t insn[IC_PAGE_WORDS];
} ic_page_t;

static ic_page_t *ic_pages[IC_PAGES];
static uint32_t ic_generation = 1;
static uint64_t ic_owner;

static uint32_t bc_generation = 1;	/* decoded-block cache (el71-native): bumped by every invalidation */

uint64_t teak_ic_invalidations;	/* program words invalidated (statistics, dev/dsp_lle.c) */
static void ic_invalidate_word(uint32_t address) {
	teak_ic_invalidations++;
	bc_generation++;
	tj_invalidate_page(address);
	ic_page_t *page = ic_pages[(address & 0xFFFFU) >> IC_PAGE_SHIFT];
	if (page != NULL)
		page->gen[address & (IC_PAGE_WORDS - 1)] = 0;
}

void teak_tcg_invalidate_program(teak_tcg_core_t *core, uint32_t address) {
	/* el71-native: leave chained translated code (its links may now be stale); the runtime requests this too */
	qatomic_set(&core->state.exit_request, 1);
	address &= TEAK_PROGRAM_ADDRESS_MASK;
	ic_invalidate_word(address);
	if (address != 0)
		ic_invalidate_word(address - 1);
}

void teak_tcg_invalidate_program_range(teak_tcg_core_t *core, uint32_t address, size_t words) {
	(void) core;
	if (words >= 0x1000) {
		if (++ic_generation == 0)
			ic_generation = 1;
		bc_generation++;
		tj_invalidate_all();
		return;
	}
	address &= TEAK_PROGRAM_ADDRESS_MASK;
	if (address != 0)
		ic_invalidate_word(address - 1);
	for (size_t i = 0; i < words; i++)
		ic_invalidate_word(address + i);
}

void teak_tcg_invalidate_all(teak_tcg_core_t *core) {
	(void) core;
	if (++ic_generation == 0)
		ic_generation = 1;
	bc_generation++;
	tj_invalidate_all();
}

size_t teak_tcg_precompile_entry(teak_tcg_core_t *core, uint32_t entry) {
	(void) core;
	(void) entry;
	return 0;
}

/* teak_decode through the cache; returns NULL when the word is not decodable */
/* el71-native: the part of program_context a decoded instruction depends on (as tj_ctx_key): program RAM -> the
 * program generation, fixed mask ROM -> nothing, banked mask ROM -> the bank.  Set by teak_jit_set_layout(). */
static uint32_t ic_rom_base = 0x10000, ic_bank_base = 0x10000, ic_bank_count;
static inline uint32_t ic_ctx_key(uint32_t address, uint32_t ctx) {
	if (ic_bank_count == 0)
		return ctx;
	if (address < ic_rom_base)
		return 0x20000000U | ctx / ic_bank_count;
	if (address + 1 < ic_bank_base)
		return 0x80000000U;
	return 0x40000000U | ctx % ic_bank_count;
}

static const teak_insn_t *ic_decode(teak_tcg_core_t *core, uint32_t address) {
	ic_page_t *page;
	uint32_t index;
	uint32_t key;

	address &= TEAK_PROGRAM_ADDRESS_MASK;
	if (ic_owner != core->cache_id) {
		ic_owner = core->cache_id;
		teak_tcg_invalidate_all(core);
	}
	page = ic_pages[address >> IC_PAGE_SHIFT];
	if (page == NULL) {
		page = g_new0(ic_page_t, 1);
		ic_pages[address >> IC_PAGE_SHIFT] = page;
	}
	index = address & (IC_PAGE_WORDS - 1);
	key = ic_ctx_key(address, core->program_context);
	if (page->gen[index] == ic_generation && page->ctx[index] == key)
		return &page->insn[index];
	/* el71-native: the slot is re-decoded for another bank/program: decoded blocks (bc_entries) point at these slots,
	 * so they must go (else a cached block of one bank runs instructions of another: "MIDI silent after the voice
	 * recorder", 2026-12-08) */
	if (page->gen[index] == ic_generation)
		bc_generation++;
	if (!teak_decode(core, address, &page->insn[index])) {
		page->gen[index] = 0;
		return NULL;
	}
	page->gen[index] = ic_generation;
	page->ctx[index] = key;
	core->cache_compiles++;
	return &page->insn[index];
}

/* ------------------------------------------------------------------------------------------------ instruction classes (tcg.c 2148..2330) */
static bool tcg_alu_uses_multiply(teak_alu_operation_t operation) {
	return operation == TEAK_ALU_MSU || operation == TEAK_ALU_SQR ||
		operation == TEAK_ALU_SQRA;
}

static bool tcg_is_repeat(const teak_insn_t *instruction) {
	return instruction->opcode == TEAK_OP_REPEAT_IMMEDIATE ||
		instruction->opcode == TEAK_OP_REPEAT_REGISTER;
}

static bool tcg_is_block_repeat(const teak_insn_t *instruction) {
	return instruction->opcode == TEAK_OP_BLOCK_REPEAT_IMMEDIATE ||
		instruction->opcode == TEAK_OP_BLOCK_REPEAT_REGISTER;
}

static bool tcg_is_delayed_return(const teak_insn_t *instruction) {
	return instruction->opcode == TEAK_OP_DELAYED_RETURN ||
		instruction->opcode == TEAK_OP_DELAYED_RETURN_INTERRUPT;
}

static uint8_t tcg_delayed_transfer_cycles(const teak_insn_t *instruction) {
	switch (instruction->opcode) {
		case TEAK_OP_DELAYED_RETURN:
		case TEAK_OP_DELAYED_RETURN_INTERRUPT:
			return 2;
		case TEAK_OP_MOV_IMM_REGISTER:
			return instruction->register_code == 12 ? 1 : 0;
		case TEAK_OP_MOV_REGISTER_REGISTER:
			return instruction->destination_register_code == 12 ? 2 : 0;
		case TEAK_OP_MOV_MIXP_REGISTER:
			return instruction->destination_register_code == 12 ? 2 : 0;
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
			return instruction->register_code == 12 ? 2 : 0;
		case TEAK_OP_MOVP_ACCUMULATOR_LOW_REGISTER:
			return instruction->destination_register_code == 12 ? 2 : 0;
		case TEAK_OP_POP_REGISTER:
		case TEAK_OP_MOV_STACK_REGISTER:
			return instruction->register_code == 12 ? 2 : 0;
		default:
			return 0;
	}
}

static bool tcg_is_loop_control(const teak_insn_t *instruction) {
	if (tcg_delayed_transfer_cycles(instruction) != 0)
		return true;

	switch (instruction->opcode) {
		case TEAK_OP_BRANCH_ABSOLUTE:
		case TEAK_OP_BRANCH_RELATIVE:
		case TEAK_OP_CALL_ABSOLUTE:
		case TEAK_OP_CALL_ACCUMULATOR:
		case TEAK_OP_CALL_RELATIVE:
		case TEAK_OP_BLOCK_REPEAT_IMMEDIATE:
		case TEAK_OP_BLOCK_REPEAT_REGISTER:
		case TEAK_OP_BREAK:
		case TEAK_OP_REPEAT_IMMEDIATE:
		case TEAK_OP_REPEAT_REGISTER:
		case TEAK_OP_RETURN:
		case TEAK_OP_RETURN_INTERRUPT:
		case TEAK_OP_RETURN_STACK:
		case TEAK_OP_DELAYED_RETURN:
		case TEAK_OP_DELAYED_RETURN_INTERRUPT:
		case TEAK_OP_TRAP:
		case TEAK_OP_UNDEFINED:
			return true;
		case TEAK_OP_ALB_REGISTER:
			return instruction->register_code == 12 && tcg_alb_modifies_operand(instruction->alb_operation);

		default:
			return false;
	}
}

static bool tcg_can_repeat(const teak_insn_t *instruction) {
	if (instruction->words != 1)
		return false;
	return instruction->opcode == TEAK_OP_BREAK || !tcg_is_loop_control(instruction);
}

static uint8_t tcg_delay_slot_cycles(const teak_insn_t *instruction) {
	switch (instruction->opcode) {
		case TEAK_OP_NOP:
		case TEAK_OP_MODA4_ACCUMULATOR:
		case TEAK_OP_MODB3_ACCUMULATOR:
		case TEAK_OP_LIMIT_ACCUMULATOR:
		case TEAK_OP_EXPONENT:
		case TEAK_OP_DIVISION_STEP:
		case TEAK_OP_MINIMUM_MAXIMUM:
		case TEAK_OP_SWAP_ACCUMULATORS:
		case TEAK_OP_BANK_EXCHANGE:
		case TEAK_OP_CONTEXT_STORE:
		case TEAK_OP_CONTEXT_RESTORE:
		case TEAK_OP_LOAD_PRODUCT_SHIFT:
		case TEAK_OP_SHIFT_CONDITIONAL:
		case TEAK_OP_SHIFT_IMMEDIATE:
		case TEAK_OP_MULTIPLY_IMMEDIATE:
		case TEAK_OP_MULTIPLY_DATA_IMM8:
		case TEAK_OP_MULTIPLY_DUAL_RN:
		case TEAK_OP_MULTIPLY_REGISTER:
		case TEAK_OP_MULTIPLY_RN_STEP:
		case TEAK_OP_MOVS_REGISTER:
		case TEAK_OP_MOVS_RN_STEP:
		case TEAK_OP_MOVS_DATA_IMM8:
		case TEAK_OP_MOVSI_REGISTER:
		case TEAK_OP_MOVR_REGISTER:
		case TEAK_OP_MOVR_RN_STEP:
		case TEAK_OP_MOVR_RN_HIGH:
		case TEAK_OP_MOVR_B_ACCUMULATOR:
		case TEAK_OP_MOV_SHORT_REGISTER:
		case TEAK_OP_MOV_ACCUMULATOR_ACCUMULATOR:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_SPECIAL:
		case TEAK_OP_MOV_SPECIAL_ACCUMULATOR:
		case TEAK_OP_MOV_MIXP_REGISTER:
		case TEAK_OP_MOV_REGISTER_MIXP:
		case TEAK_OP_MOV_REGISTER_ICR:
		case TEAK_OP_MOV_REGISTER_B_ACCUMULATOR:
		case TEAK_OP_PUSH_REGISTER:
		case TEAK_OP_POP_REGISTER:
		case TEAK_OP_MOV_IMM8_ACCUMULATOR_LOW:
		case TEAK_OP_MOV_DATA_IMM8_REGISTER:
		case TEAK_OP_MOV_DATA_IMM8_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_IMM8_ACCUMULATOR_HIGH_EU:
		case TEAK_OP_MOV_REGISTER_DATA_IMM8:
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
		case TEAK_OP_MOV_REGISTER_DATA_RN_STEP:
		case TEAK_OP_MOV_DATA_RN_STEP_B_ACCUMULATOR:
		case TEAK_OP_MOV_REGISTER_REGISTER:
		case TEAK_OP_MOV_STACK_REGISTER:
		case TEAK_OP_MOV_DATA_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET7:
		case TEAK_OP_ALU_REGISTER_ACCUMULATOR:
		case TEAK_OP_ALU_RN_STEP_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_ALU_DATA_IMM8_ACCUMULATOR:
		case TEAK_OP_TEST_ACCUMULATOR_DATA_IMM8:
		case TEAK_OP_TSTB_IMM8:
		case TEAK_OP_TSTB_REGISTER:
		case TEAK_OP_TSTB_RN_STEP:
		case TEAK_OP_MODIFY_RN:
		case TEAK_OP_LOAD_MODI:
		case TEAK_OP_LOAD_MODJ:
		case TEAK_OP_LOAD_STEPI:
		case TEAK_OP_LOAD_STEPJ:
		case TEAK_OP_BREAK:
			return 1;

		case TEAK_OP_NORMALIZE:
			return 2;

		case TEAK_OP_ALU_IMMEDIATE_ACCUMULATOR:
			return instruction->words;

		case TEAK_OP_ALU_DATA_IMM16_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET16_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_IMM16_ACCUMULATOR:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_IMM16:
		case TEAK_OP_MOV_DATA_R7_OFFSET16_ACCUMULATOR:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET16:
		case TEAK_OP_ALB_DATA_IMM8:
		case TEAK_OP_ALB_RN_STEP:
		case TEAK_OP_ALB_REGISTER:
		case TEAK_OP_MULTIPLY_RN_IMMEDIATE:
		case TEAK_OP_MOV_IMM_REGISTER:
		case TEAK_OP_MOV_IMM_B_ACCUMULATOR:
		case TEAK_OP_PUSH_IMMEDIATE:
			return 2;

		case TEAK_OP_MOVP_ACCUMULATOR_LOW_REGISTER:
		case TEAK_OP_MOVP_RN_RN:
			return 3;

		case TEAK_OP_MOVD_RN_RN:
			return 4;

		default:
			return 0;
	}
}

static inline __attribute__((always_inline)) bool cond_true(const teak_state_t *s, teak_condition_t condition) {
	switch (condition) {
		case TEAK_COND_TRUE:
			return true;
		case TEAK_COND_EQ:
			return s->fz;
		case TEAK_COND_NEQ:
			return !s->fz;
		case TEAK_COND_GT:
			return !(s->fz | s->fm);
		case TEAK_COND_GE:
			return !s->fm;
		case TEAK_COND_LT:
			return s->fm;
		case TEAK_COND_LE:
			return s->fm | s->fz;
		case TEAK_COND_NN:
			return !s->fn;
		case TEAK_COND_C:
			return s->fc0;
		case TEAK_COND_V:
			return s->fv;
		case TEAK_COND_E:
			return s->fe;
		case TEAK_COND_L:
			return s->flm | s->fvl;
		case TEAK_COND_NR:
			return !s->fr;
		case TEAK_COND_NIU0:
			return !s->iu[0];
		case TEAK_COND_IU0:
			return s->iu[0];
		case TEAK_COND_IU1:
			return s->iu[1];
		default:
			g_assert_not_reached();
	}
}

/* ------------------------------------------------------------------------------------------------ operand helpers */
static inline uint16_t insn_end(const teak_insn_t *instruction) {
	return (uint16_t) (instruction->address + instruction->words);
}

static inline __attribute__((always_inline)) uint16_t *rn_old(teak_state_t *s, uint8_t register_code) {
	g_assert(register_code < 8);
	if (register_code < 6)
		return &s->r[register_code];
	if (register_code == 6)
		return &s->r[7];
	return &s->y[0];
}

static void push_pc(ix_t *x, uint32_t return_address) {
	teak_state_t *s = x->s;
	uint16_t sp = s->sp;

	sp--;
	dwrite(x, sp, return_address & 0xFFFFU);
	if (!s->cpc) {
		sp--;
		dwrite(x, sp, return_address >> 16);
	}
	s->sp = sp;
}

static uint32_t pop_pc(ix_t *x, uint16_t stack_adjust) {
	teak_state_t *s = x->s;
	uint16_t sp = s->sp;
	uint32_t first;
	uint32_t target;

	first = dread(x, sp);
	sp++;
	if (s->cpc) {
		target = first;
	} else {
		uint32_t second = dread(x, sp);
		sp++;
		target = first << 16 | second;
	}
	sp += stack_adjust;
	s->sp = sp;
	return target;
}

static void push_value(ix_t *x, uint16_t value) {
	uint16_t sp = x->s->sp - 1;
	dwrite(x, sp, value);
	x->s->sp = sp;
}

static uint16_t pop_value(ix_t *x) {
	uint16_t sp = x->s->sp;
	uint16_t value = dread(x, sp);
	x->s->sp = sp + 1;
	return value;
}

static inline uint16_t reg_read(ix_t *x, const teak_insn_t *instruction, uint8_t register_code) {
	if (register_code == 12)
		return insn_end(instruction);
	return tcg_read_register(x->core, x->s, register_code);
}

static inline uint16_t mov_reg_read(ix_t *x, const teak_insn_t *instruction, uint8_t register_code) {
	if (register_code == 12)
		return insn_end(instruction);
	return tcg_mov_read_register(x->core, x->s, register_code);
}

static inline void reg_write(ix_t *x, uint8_t register_code, uint16_t value) {
	tcg_write_register(x->core, x->s, register_code, value);
}

static inline void mov_reg_write(ix_t *x, uint8_t register_code, uint16_t value) {
	tcg_mov_write_register(x->core, x->s, register_code, value);
}

static inline __attribute__((always_inline)) uint64_t *ab(teak_state_t *s, uint8_t accumulator) {
	return tcg_accumulator(s, accumulator);
}

static inline __attribute__((always_inline)) uint64_t *acc_reg(teak_state_t *s, uint8_t register_code) {
	if (register_code >= 16 && register_code <= 19)
		return &s->b[register_code & 1U];
	g_assert(register_code >= 24 && register_code <= 29);
	return &s->a[register_code & 1U];
}

static inline __attribute__((always_inline)) bool is_acc_reg(uint8_t register_code) {
	return (register_code >= 16 && register_code <= 19) || (register_code >= 24 && register_code <= 29);
}

static inline uint16_t imm8_address(const teak_state_t *s, uint8_t memory_address) {
	return (uint16_t) (s->page << 8 | memory_address);
}

static inline uint16_t r7_address(const teak_state_t *s, int16_t offset) {
	return (uint16_t) (s->r[7] + offset);
}

static inline __attribute__((always_inline)) uint16_t rn_address(teak_state_t *s, uint8_t address_register, teak_step_t step_mode, bool disable_modulo) {
	uint16_t address = s->r[address_register];
	int32_t step;
	uint32_t updated;

	if (step_mode == TEAK_STEP_ZERO)
		return address;
	switch (step_mode) {
		case TEAK_STEP_INCREASE:
			step = 1;
			break;
		case TEAK_STEP_DECREASE:
			step = -1;
			break;
		default:
			step = sextract32(address_register < 4 ? s->stepi : s->stepj, 0, 7);
			break;
	}
	if (!disable_modulo && address_register < TEAK_MODULO_REGISTERS) {
		const teak_modulo_step_t *m = &s->modulo_steps[address_register][step_mode - TEAK_STEP_INCREASE];
		uint32_t low = address & m->mask;
		updated = (low + (uint32_t) step) & m->mask;
		if (low == m->boundary)
			updated = m->wrap_target;
		updated |= address & ~m->mask;
	} else {
		updated = address + (uint32_t) step;
	}
	s->r[address_register] = (uint16_t) updated;
	return address;
}

/* ------------------------------------------------------------------------------------------------ ALU */
static inline __attribute__((always_inline)) void saturate(teak_state_t *s, uint64_t *value, bool disabled) {
	uint64_t v = *value;
	bool condition = v != (uint64_t) (int64_t) (int32_t) v;

	if (disabled)
		condition = false;
	if (condition)
		*value = (int64_t) v < 0 ? (uint64_t) (int64_t) INT32_MIN : (uint64_t) INT32_MAX;
	s->flm |= condition;
}

static inline __attribute__((always_inline)) void add_sub_flags(teak_state_t *s, uint64_t left, uint64_t right, uint64_t result, bool subtract) {
	uint64_t adjusted = subtract ? ~right : right;
	uint8_t flag;

	s->fc0 = (result >> TEAK_ACCUMULATOR_BITS) & 1U;
	flag = (((left ^ result) & ~(left ^ adjusted)) >> TEAK_ACCUMULATOR_SIGN_BIT) & 1U;
	s->fv = flag;
	s->fvl |= flag;
}

static void arithmetic_flags_eq(teak_state_t *s, uint64_t value, bool carry_ne, uint64_t carry_value, uint64_t overflow_value) {
	uint8_t flag = carry_ne ? value != carry_value : value == carry_value;
	s->fc0 = flag;
	flag = value == overflow_value;
	s->fv = flag;
	s->fvl |= flag;
}

static inline __attribute__((always_inline)) void alu_accumulator(teak_state_t *s, uint8_t index, teak_alu_operation_t operation, uint64_t operand) {
	uint64_t value = s->a[index] & TEAK_ACCUMULATOR_MASK;
	uint64_t normalized = operand & TEAK_ACCUMULATOR_MASK;
	uint64_t result = 0;
	bool comparison = false;
	bool saturating = false;

	switch (operation) {
		case TEAK_ALU_OR:
			result = value | normalized;
			break;
		case TEAK_ALU_AND:
			result = value & normalized;
			break;
		case TEAK_ALU_XOR:
			result = value ^ normalized;
			break;
		case TEAK_ALU_ADD:
		case TEAK_ALU_ADDH:
		case TEAK_ALU_ADDL:
			result = value + normalized;
			add_sub_flags(s, value, normalized, result, false);
			saturating = true;
			break;
		case TEAK_ALU_CMP:
		case TEAK_ALU_CMPU:
			comparison = true;
			QEMU_FALLTHROUGH;
		case TEAK_ALU_SUB:
		case TEAK_ALU_SUBH:
		case TEAK_ALU_SUBL:
			result = value - normalized;
			add_sub_flags(s, value, normalized, result, true);
			saturating = !comparison;
			break;
		default:
			g_assert_not_reached();
	}
	result = (uint64_t) sx36(result);
	flags64(s, result);
	if (comparison)
		return;
	if (saturating)
		saturate(s, &result, s->sata);
	s->a[index] = result;
}

static inline __attribute__((always_inline)) uint64_t shifted_product(const teak_state_t *s) {
	uint64_t product = s->p[0] | (uint64_t) s->product_extension[0] * 0xF00000000ULL;
	int64_t p = sx36(product);

	switch (s->product_shift) {
		case 1:
			return (uint64_t) (p >> 1);
		case 2:
			return (uint64_t) p << 1;
		case 3:
			return (uint64_t) p << 2;
		default:
			return (uint64_t) p;
	}
}

static inline __attribute__((always_inline)) uint64_t aligned_product(const teak_state_t *s) {
	uint64_t product = shifted_product(s);
	product >>= 16;
	return (uint64_t) ((int64_t) (product << 40) >> 40);
}

static inline __attribute__((always_inline)) uint64_t multiply_addend(const teak_state_t *s, const teak_insn_t *instruction, bool aligned) {
	bool register_operand = instruction->opcode == TEAK_OP_MULTIPLY_REGISTER ||
		instruction->opcode == TEAK_OP_ALU_REGISTER_ACCUMULATOR;
	bool accumulator_register = instruction->register_code == 24 || instruction->register_code == 25;

	if (register_operand && accumulator_register)
		return s->a[instruction->register_code & 1U];
	return aligned ? aligned_product(s) : shifted_product(s);
}

static inline __attribute__((always_inline)) void multiply(teak_state_t *s, uint16_t x, bool unsigned_x, bool unsigned_y) {
	uint32_t x_factor = unsigned_x ? (uint32_t) x : (uint32_t) (int32_t) (int16_t) x;
	uint16_t y = s->y[0];
	uint32_t y_factor = unsigned_y ? (uint32_t) y : (uint32_t) (int32_t) (int16_t) y;
	uint32_t product = x_factor * y_factor;

	s->x[0] = x;
	s->p[0] = product;
	s->product_extension[0] = (unsigned_x && unsigned_y) ? 0 : product >> 31;
}

static inline __attribute__((always_inline)) void multiply_operation(teak_state_t *s, const teak_insn_t *instruction, teak_multiply_operation_t op,
	uint16_t x
) {
	uint8_t index = instruction->accumulator_index;
	bool unsigned_x = false;
	bool unsigned_y = false;

	switch (op) {
		case TEAK_MULTIPLY_MPY:
			break;
		case TEAK_MULTIPLY_MPYSU:
			unsigned_x = true;
			break;
		case TEAK_MULTIPLY_MAC:
			alu_accumulator(s, index, TEAK_ALU_ADD, multiply_addend(s, instruction, false));
			break;
		case TEAK_MULTIPLY_MACUS:
			alu_accumulator(s, index, TEAK_ALU_ADD, multiply_addend(s, instruction, false));
			unsigned_y = true;
			break;
		case TEAK_MULTIPLY_MACSU:
			alu_accumulator(s, index, TEAK_ALU_ADD, multiply_addend(s, instruction, false));
			unsigned_x = true;
			break;
		case TEAK_MULTIPLY_MAA:
			alu_accumulator(s, index, TEAK_ALU_ADD, multiply_addend(s, instruction, true));
			break;
		case TEAK_MULTIPLY_MACUU:
			alu_accumulator(s, index, TEAK_ALU_ADD, multiply_addend(s, instruction, false));
			unsigned_x = true;
			unsigned_y = true;
			break;
		case TEAK_MULTIPLY_MAASU:
			alu_accumulator(s, index, TEAK_ALU_ADD, multiply_addend(s, instruction, true));
			unsigned_x = true;
			break;
		case TEAK_MULTIPLY_MSU:
			alu_accumulator(s, index, TEAK_ALU_SUB, multiply_addend(s, instruction, false));
			break;
		default:
			g_assert_not_reached();
	}
	multiply(s, x, unsigned_x, unsigned_y);
}

static void alu_multiply_operation(teak_state_t *s, const teak_insn_t *instruction, uint16_t operand) {
	teak_multiply_operation_t op;

	switch (instruction->alu_operation) {
		case TEAK_ALU_MSU:
			op = TEAK_MULTIPLY_MSU;
			break;
		case TEAK_ALU_SQR:
			op = TEAK_MULTIPLY_MPY;
			break;
		case TEAK_ALU_SQRA:
			op = TEAK_MULTIPLY_MAC;
			break;
		default:
			g_assert_not_reached();
	}
	if (instruction->alu_operation != TEAK_ALU_MSU)
		s->y[0] = operand;
	multiply_operation(s, instruction, op, operand);
}

static bool alu_sign_extends_16(teak_alu_operation_t operation) {
	switch (operation) {
		case TEAK_ALU_OR:
		case TEAK_ALU_AND:
		case TEAK_ALU_XOR:
		case TEAK_ALU_TST0:
		case TEAK_ALU_TST1:
		case TEAK_ALU_ADDL:
		case TEAK_ALU_SUBL:
		case TEAK_ALU_CMPU:
			return false;
		default:
			return true;
	}
}

static bool alu_shifts_operand(teak_alu_operation_t operation) {
	return operation == TEAK_ALU_ADDH || operation == TEAK_ALU_SUBH;
}

static void accumulator_test(teak_state_t *s, uint8_t index, bool ones, uint16_t operand) {
	uint16_t mask = (uint16_t) s->a[index];
	uint16_t masked = operand & mask;
	s->fz = ones ? masked == mask : masked == 0;
}

static void accumulator_product_test(teak_state_t *s, uint8_t index, bool ones) {
	uint64_t product = shifted_product(s);
	uint64_t mask = ext16s((uint32_t) s->a[index]) & TEAK_ACCUMULATOR_MASK;
	product &= mask;
	s->fz = ones ? product == mask : product == 0;
}

/* operand of the 16-bit ALU forms (tcg_emit_alu_data_accumulator) */
static void alu_value16(teak_state_t *s, const teak_insn_t *instruction, uint16_t operand) {
	teak_alu_operation_t op = instruction->alu_operation;
	uint64_t value;

	if (op == TEAK_ALU_TST0 || op == TEAK_ALU_TST1) {
		accumulator_test(s, instruction->accumulator_index, op == TEAK_ALU_TST1, operand);
		return;
	}
	if (tcg_alu_uses_multiply(op)) {
		alu_multiply_operation(s, instruction, operand);
		return;
	}
	value = operand;
	if (alu_sign_extends_16(op))
		value = ext16s(operand);
	if (alu_shifts_operand(op))
		value <<= 16;
	alu_accumulator(s, instruction->accumulator_index, op, value);
}

static void alu_register_accumulator(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	teak_alu_operation_t op = instruction->alu_operation;
	uint8_t reg = instruction->register_code;

	if (op == TEAK_ALU_TST0 || op == TEAK_ALU_TST1) {
		if (reg == 11) {
			accumulator_product_test(s, instruction->accumulator_index, op == TEAK_ALU_TST1);
			return;
		}
		accumulator_test(s, instruction->accumulator_index, op == TEAK_ALU_TST1, mov_reg_read(x, instruction, reg));
		return;
	}
	if (tcg_alu_uses_multiply(op)) {
		alu_multiply_operation(s, instruction, mov_reg_read(x, instruction, reg));
		return;
	}
	if (reg == 11) {
		alu_accumulator(s, instruction->accumulator_index, op, shifted_product(s));
		return;
	}
	if (reg == 24 || reg == 25) {
		alu_accumulator(s, instruction->accumulator_index, op, s->a[reg - 24] & TEAK_ACCUMULATOR_MASK);
		return;
	}
	{
		uint16_t operand = mov_reg_read(x, instruction, reg);
		uint64_t value = operand;
		if (alu_sign_extends_16(op))
			value = ext16s(operand);
		if (alu_shifts_operand(op))
			value <<= 16;
		alu_accumulator(s, instruction->accumulator_index, op, value);
	}
}

static void alu_immediate_accumulator(teak_state_t *s, const teak_insn_t *instruction) {
	teak_alu_operation_t op = instruction->alu_operation;
	uint8_t index = instruction->accumulator_index;

	if (op == TEAK_ALU_TST0 || op == TEAK_ALU_TST1) {
		accumulator_test(s, index, op == TEAK_ALU_TST1, instruction->immediate);
		return;
	}
	if (op == TEAK_ALU_AND && instruction->words == 1) {
		uint64_t preserved = s->a[index] & 0xFF00U;
		alu_accumulator(s, index, op, instruction->alu_operand);
		s->a[index] = (s->a[index] & 0xFFFFFFFFFFFF00FFULL) | preserved;
		return;
	}
	alu_accumulator(s, index, op, instruction->alu_operand);
}

/* ------------------------------------------------------------------------------------------------ shifts */
static inline __attribute__((always_inline)) uint64_t shift_left(teak_state_t *s, uint64_t value, uint32_t amount) {
	int64_t canonical = sx36(value);
	uint64_t result = value << amount;
	int64_t temporary = (int64_t) (value << (TEAK_ACCUMULATOR_HOST_SHIFT + amount)) >> (TEAK_ACCUMULATOR_HOST_SHIFT + amount);
	uint8_t overflow = canonical != temporary;

	if (s->s == 0)
		s->fv = overflow;
	s->fvl |= overflow & (s->s == 0);
	s->fc0 = (result >> TEAK_ACCUMULATOR_BITS) & 1U;
	return result;
}

static inline __attribute__((always_inline)) uint64_t shift_right(teak_state_t *s, uint64_t value, uint32_t amount) {
	int64_t canonical = sx36(value);
	uint64_t carry = value >> (amount - 1);
	uint64_t result = s->s == 0 ? (uint64_t) (canonical >> amount) : value >> amount;

	if (s->s == 0)
		s->fv = 0;
	s->fc0 = carry & 1U;
	return result;
}

static inline __attribute__((always_inline)) uint64_t shift_zero(teak_state_t *s, uint64_t value) {
	s->fc0 = 0;
	if (s->s == 0)
		s->fv = 0;
	return value;
}

static void shift_bus(teak_state_t *state, uint64_t canonical, int16_t shift, uint8_t destination) {
	int64_t signed_value = sx36(canonical);
	uint64_t result;
	uint8_t carry = 0;
	uint8_t overflow = 0;

	if (shift > 0) {
		uint16_t amount = shift;
		if (amount < TEAK_ACCUMULATOR_BITS) {
			result = canonical << amount & TEAK_ACCUMULATOR_MASK;
			carry = canonical >> (TEAK_ACCUMULATOR_BITS - amount) & 1U;
			overflow = sx36(result) >> amount != signed_value;
		} else {
			result = 0;
			if (amount == TEAK_ACCUMULATOR_BITS)
				carry = canonical & 1U;
			overflow = canonical != 0;
		}
	} else if (shift < 0) {
		uint16_t amount = -(int32_t) shift;
		bool negative = canonical & TEAK_ACCUMULATOR_SIGN;

		if (amount < TEAK_ACCUMULATOR_BITS) {
			carry = canonical >> (amount - 1) & 1U;
			result = state->s ? canonical >> amount : (uint64_t) (signed_value >> amount) & TEAK_ACCUMULATOR_MASK;
		} else {
			if (amount == TEAK_ACCUMULATOR_BITS)
				carry = negative;
			result = !state->s && negative ? TEAK_ACCUMULATOR_MASK : 0;
		}
	} else {
		result = canonical;
	}

	state->fc0 = carry;
	if (!state->s) {
		state->fv = overflow;
		state->fvl |= overflow;
	}
	tcg_set_accumulator_value_flags(state, result);
	*tcg_accumulator(state, destination) = (uint64_t) sx36(result);
}

/* tcg_emit_shift_by_value: inline form for |shift| < 36, helper beyond */
static void shift_by_value(teak_state_t *s, uint8_t source, uint8_t destination) {
	int32_t shift = (int16_t) s->shift_value;
	uint32_t bound = (uint32_t) (shift + TEAK_ACCUMULATOR_BITS - 1);

	if (bound > 2 * (TEAK_ACCUMULATOR_BITS - 1)) {
		shift_bus(s, *ab(s, source) & TEAK_ACCUMULATOR_MASK, (int16_t) s->shift_value, destination);
		return;
	}

	int64_t sh = shift;
	uint64_t left = sh > 0 ? (uint64_t) sh : 0;
	uint64_t right = -sh > 0 ? (uint64_t) -sh : 0;
	uint64_t canonical = *ab(s, source) & TEAK_ACCUMULATOR_MASK;
	int64_t signed_value = sx36(canonical);
	uint64_t left_result = (canonical << left) & TEAK_ACCUMULATOR_MASK;
	uint64_t carry = canonical >> (TEAK_ACCUMULATOR_BITS - left);
	uint8_t overflow = (sx36(left_result) >> left) != signed_value;
	uint64_t right_result;

	carry |= (canonical << 1) >> right;
	right_result = canonical >> right;
	if (s->s == 0)
		right_result = (uint64_t) (signed_value >> right) & TEAK_ACCUMULATOR_MASK;
	if (!(sh > 0))
		left_result = right_result;

	s->fc0 = carry & 1U;
	if (s->s == 0)
		s->fv = overflow;
	s->fvl |= (s->s == 0) ? overflow : 0;
	left_result = (uint64_t) sx36(left_result);
	flags64(s, left_result);
	*ab(s, destination) = left_result;
}

static void shift_immediate(teak_state_t *s, const teak_insn_t *instruction) {
	uint64_t value = *ab(s, instruction->source_accumulator) & TEAK_ACCUMULATOR_MASK;
	uint64_t result;

	if (instruction->shift > 0)
		result = shift_left(s, value, instruction->shift);
	else if (instruction->shift < 0)
		result = shift_right(s, value, -instruction->shift);
	else
		result = shift_zero(s, value);
	result = (uint64_t) sx36(result & TEAK_ACCUMULATOR_MASK);
	flags64(s, result);
	*ab(s, instruction->destination_accumulator) = result;
}

static void modify_accumulator(teak_state_t *s, const teak_insn_t *instruction) {
	uint64_t *accumulator;
	uint64_t value;
	uint64_t result;
	uint8_t old_carry;

	if (instruction->moda_operation == TEAK_MODA_RESERVED)
		return;
	accumulator = instruction->opcode == TEAK_OP_MODB3_ACCUMULATOR ? &s->b[instruction->accumulator_index] :
		&s->a[instruction->accumulator_index];
	value = *accumulator & TEAK_ACCUMULATOR_MASK;
	switch (instruction->moda_operation) {
		case TEAK_MODA_SHR:
			result = shift_right(s, value, 1);
			break;
		case TEAK_MODA_SHR4:
			result = shift_right(s, value, 4);
			break;
		case TEAK_MODA_SHL:
			result = shift_left(s, value, 1);
			break;
		case TEAK_MODA_SHL4:
			result = shift_left(s, value, 4);
			break;
		case TEAK_MODA_ROR:
			old_carry = s->fc0;
			result = value >> 1 | (uint64_t) old_carry << TEAK_ACCUMULATOR_SIGN_BIT;
			s->fc0 = value & 1U;
			break;
		case TEAK_MODA_ROL:
			old_carry = s->fc0;
			result = value << 1 | old_carry;
			s->fc0 = (value >> TEAK_ACCUMULATOR_SIGN_BIT) & 1U;
			break;
		case TEAK_MODA_CLR:
			result = 0;
			break;
		case TEAK_MODA_NOT:
			result = ~value;
			break;
		case TEAK_MODA_NEG:
			result = -value;
			arithmetic_flags_eq(s, value, true, 0, TEAK_ACCUMULATOR_SIGN);
			break;
		case TEAK_MODA_RND:
			result = value + 0x8000;
			add_sub_flags(s, value, 0x8000, result, false);
			break;
		case TEAK_MODA_PACR:
			value = shifted_product(s) & TEAK_ACCUMULATOR_MASK;
			result = value + 0x8000;
			add_sub_flags(s, value, 0x8000, result, false);
			break;
		case TEAK_MODA_CLRR:
			result = 0x8000;
			break;
		case TEAK_MODA_INC:
			result = value + 1;
			arithmetic_flags_eq(s, value, false, TEAK_ACCUMULATOR_MASK, TEAK_ACCUMULATOR_MAX);
			break;
		case TEAK_MODA_DEC:
			result = value - 1;
			arithmetic_flags_eq(s, value, false, 0, TEAK_ACCUMULATOR_SIGN);
			break;
		case TEAK_MODA_COPY:
			result = s->a[instruction->accumulator_index ^ 1U];
			break;
		default:
			g_assert_not_reached();
	}
	result = (uint64_t) sx36(result & TEAK_ACCUMULATOR_MASK);
	flags64(s, result);
	*accumulator = result;
}

static void limit_accumulator(teak_state_t *s, const teak_insn_t *instruction) {
	int64_t value = (int64_t) s->a[instruction->source_accumulator];
	int64_t result = value;

	if (value > INT32_MAX)
		result = INT32_MAX;
	if (value < (int64_t) INT32_MIN)
		result = INT32_MIN;
	s->flm |= result != value;
	flags64(s, (uint64_t) result);
	s->a[instruction->destination_accumulator] = (uint64_t) result;
}

static uint64_t exponent_16(uint16_t value) {
	return (uint64_t) (uint32_t) (int32_t) (int16_t) value << 16;
}

static void exponent(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint64_t value;
	uint64_t normalized;
	int64_t e;

	switch (instruction->exponent_source) {
		case TEAK_EXPONENT_REGISTER:
			if (instruction->register_code == 24 || instruction->register_code == 25)
				value = s->a[instruction->register_code & 1U];
			else
				value = exponent_16(reg_read(x, instruction, instruction->register_code));
			break;
		case TEAK_EXPONENT_B_ACCUMULATOR:
			value = s->b[instruction->accumulator_index];
			break;
		case TEAK_EXPONENT_RN_STEP:
			value = exponent_16(dread(x, rn_address(s, instruction->address_register, instruction->step, false)));
			break;
		default:
			g_assert_not_reached();
	}
	value &= TEAK_ACCUMULATOR_MASK;
	normalized = (value & TEAK_ACCUMULATOR_SIGN) ? value ^ TEAK_ACCUMULATOR_MASK : value;
	e = (int64_t) clz64(normalized) - 33;
	s->shift_value = (uint16_t) e;
	if (instruction->write_accumulator)
		s->a[instruction->destination_accumulator] = (uint64_t) e;
}

static void division_step(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint64_t divisor = (uint64_t) dread(x, imm8_address(s, instruction->memory_address)) << 15;
	uint64_t value = s->a[instruction->accumulator_index];
	uint64_t difference = value - divisor;
	uint64_t result = (int64_t) difference < 0 ? value << 1 : (difference << 1) + 1;

	result = (uint64_t) sx36(result & TEAK_ACCUMULATOR_MASK);
	flags64(s, result);
	s->a[instruction->accumulator_index] = result;
}

static void modify_rn(teak_state_t *s, const teak_insn_t *instruction) {
	rn_address(s, instruction->address_register, instruction->step, instruction->disable_modulo);
	s->fr = s->r[instruction->address_register] == 0;
}

static void normalize(teak_state_t *s, const teak_insn_t *instruction) {
	uint64_t value;
	uint64_t result;

	if (s->fn)
		return;
	value = s->a[instruction->accumulator_index] & TEAK_ACCUMULATOR_MASK;
	result = shift_left(s, value, 1);
	result = (uint64_t) sx36(result & TEAK_ACCUMULATOR_MASK);
	flags64(s, result);
	s->a[instruction->accumulator_index] = result;
	modify_rn(s, instruction);
}

enum { SA0, SA1, SB0, SB1 };
typedef struct swap_mapping_t {
	uint8_t src[4];
	uint8_t flags;
} swap_mapping_t;

static void swap_accumulators(teak_state_t *s, const teak_insn_t *instruction) {
	static const swap_mapping_t mappings[TEAK_SWAP_OPERATION_COUNT] = {
		[TEAK_SWAP_A0_B0] = { { SB0, SA1, SA0, SB1 }, SB0 },
		[TEAK_SWAP_A0_B1] = { { SB1, SA1, SB0, SA0 }, SB1 },
		[TEAK_SWAP_A1_B0] = { { SA0, SB0, SA1, SB1 }, SB0 },
		[TEAK_SWAP_A1_B1] = { { SA0, SB1, SB0, SA1 }, SB1 },
		[TEAK_SWAP_A0_B0_A1_B1] = { { SB0, SB1, SA0, SA1 }, SB0 },
		[TEAK_SWAP_A0_B1_A1_B0] = { { SB1, SB0, SA1, SA0 }, SB1 },
		[TEAK_SWAP_A0_TO_B0_TO_A1] = { { SA0, SB0, SA0, SB1 }, SB0 },
		[TEAK_SWAP_A0_TO_B1_TO_A1] = { { SA0, SB1, SB0, SA0 }, SB1 },
		[TEAK_SWAP_A1_TO_B0_TO_A0] = { { SB0, SA1, SA1, SB1 }, SB0 },
		[TEAK_SWAP_A1_TO_B1_TO_A0] = { { SB1, SA1, SB0, SA1 }, SB1 },
		[TEAK_SWAP_B0_TO_A0_TO_B1] = { { SB0, SA1, SB0, SA0 }, SB0 },
		[TEAK_SWAP_B0_TO_A1_TO_B1] = { { SA0, SB0, SB0, SA1 }, SB0 },
		[TEAK_SWAP_B1_TO_A0_TO_B0] = { { SB1, SA1, SA0, SB1 }, SB1 },
		[TEAK_SWAP_B1_TO_A1_TO_B0] = { { SA0, SB1, SA1, SB1 }, SB1 },
	};
	const swap_mapping_t *m = &mappings[instruction->swap_operation];
	uint64_t v[4] = { s->a[0], s->a[1], s->b[0], s->b[1] };

	s->a[0] = v[m->src[0]];
	s->a[1] = v[m->src[1]];
	s->b[0] = v[m->src[2]];
	s->b[1] = v[m->src[3]];
	flags64(s, v[m->flags]);
}

static void bank_exchange(teak_state_t *s, const teak_insn_t *instruction) {
	uint16_t t;

	if ((instruction->immediate & TEAK_BANK_CFGI) != 0) {
		uint8_t b = s->stepi;
		s->stepi = s->stepib;
		s->stepib = b;
		t = s->modi;
		s->modi = s->modib;
		s->modib = t;
		teak_update_modulo_steps(s);
	}
	if ((instruction->immediate & TEAK_BANK_R4) != 0) {
		t = s->r[4];
		s->r[4] = s->r4b;
		s->r4b = t;
	}
	if ((instruction->immediate & TEAK_BANK_R1) != 0) {
		t = s->r[1];
		s->r[1] = s->r1b;
		s->r1b = t;
	}
	if ((instruction->immediate & TEAK_BANK_R0) != 0) {
		t = s->r[0];
		s->r[0] = s->r0b;
		s->r0b = t;
	}
}

static void minimum_maximum(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint16_t r0 = s->r[0];
	uint16_t pointer = rn_address(s, instruction->address_register, instruction->step, false);
	int64_t candidate;
	int64_t current;
	bool predicate;

	if (instruction->memory_source)
		candidate = (int64_t) ext16s(dread(x, pointer));
	else
		candidate = (int64_t) s->a[instruction->accumulator_index ^ 1U];
	current = (int64_t) s->a[instruction->accumulator_index];
	switch (instruction->minmax_operation) {
		case TEAK_MINMAX_MAX_GE:
			predicate = candidate >= current;
			break;
		case TEAK_MINMAX_MAX_GT:
			predicate = candidate > current;
			break;
		case TEAK_MINMAX_MIN_LE:
			predicate = candidate <= current;
			break;
		case TEAK_MINMAX_MIN_LT:
			predicate = candidate < current;
			break;
		default:
			g_assert_not_reached();
	}
	if (predicate) {
		s->a[instruction->accumulator_index] = (uint64_t) candidate;
		s->mixp = r0;
	}
	s->fm = predicate;
}

/* ------------------------------------------------------------------------------------------------ moves */
static void mov_register_register(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint8_t source = instruction->register_code;
	uint8_t destination = instruction->destination_register_code;
	bool a_destination = destination >= 24 && destination <= 29;
	bool b_destination = destination >= 16 && destination <= 19;

	if (destination == 12)
		return;
	if ((source == 24 || source == 25) && (a_destination || b_destination)) {
		uint64_t value = *acc_reg(s, source);
		flags64(s, value);
		*acc_reg(s, destination) = value;
		return;
	}
	if (source == 11 && a_destination) {
		uint64_t product = shifted_product(s);
		flags64(s, product);
		*acc_reg(s, destination) = product;
		return;
	}
	mov_reg_write(x, destination, mov_reg_read(x, instruction, source));
	if (source == 11 && b_destination)
		flags64(s, shifted_product(s));
}

static void mov_b_accumulator(teak_state_t *s, uint8_t index, uint16_t value) {
	uint64_t accumulator = ext16s(value);
	flags64(s, accumulator);
	s->b[index] = accumulator;
}

static void mov_register_b_accumulator(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;

	if (instruction->register_code == 24 || instruction->register_code == 25) {
		uint64_t value = s->a[instruction->register_code - 24];
		flags64(s, value);
		s->b[instruction->accumulator_index] = value;
		return;
	}
	mov_b_accumulator(s, instruction->accumulator_index, mov_reg_read(x, instruction, instruction->register_code));
}

static void mov_data_rn_step_register(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint8_t reg = instruction->register_code;
	uint16_t value;
	uint64_t accumulator;

	if (reg == 12)
		return;
	value = dread(x, rn_address(s, instruction->address_register, instruction->step, instruction->disable_modulo));
	if (reg <= 7) {
		*rn_old(s, reg) = value;
		return;
	}
	if (reg == 31) {
		s->shift_value = value;
		return;
	}
	if (!is_acc_reg(reg)) {
		mov_reg_write(x, reg, value);
		return;
	}
	if (reg >= 24 && reg <= 25)
		accumulator = ext16s(value);
	else if (reg <= 17 || reg >= 28)
		accumulator = (uint64_t) (int64_t) (int32_t) ((uint32_t) value << 16);
	else
		accumulator = value;
	flags64(s, accumulator);
	*acc_reg(s, reg) = accumulator;
}

static void mov_register_data_rn_step(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint8_t reg = instruction->register_code;
	bool full_accumulator = reg == 24 || reg == 25;
	bool accumulator_half = is_acc_reg(reg) && !full_accumulator;
	uint16_t value;
	uint16_t address;

	if (reg <= 7) {
		value = *rn_old(s, reg);
	} else if (!accumulator_half) {
		value = mov_reg_read(x, instruction, reg);
	} else {
		uint64_t accumulator = *acc_reg(s, reg);
		bool high = reg <= 17 || reg >= 28;
		saturate(s, &accumulator, s->sat);
		if (high)
			accumulator >>= 16;
		value = (uint16_t) accumulator;
	}
	address = rn_address(s, instruction->address_register, instruction->step, instruction->disable_modulo);
	dwrite(x, address, value);
}

static void mov_imm_accumulator(teak_state_t *s, uint8_t register_code, uint16_t value) {
	uint64_t accumulator;

	if (register_code <= 25)
		accumulator = ext16s(value);
	else if (register_code <= 27)
		accumulator = value;
	else
		accumulator = (uint64_t) ((int64_t) (int16_t) value * 0x10000);
	flags64(s, accumulator);
	s->a[register_code & 1U] = accumulator;
}

static void accumulator_extension(uint64_t *accumulator, uint16_t extension) {
	uint64_t value = (*accumulator & UINT32_MAX) | (uint64_t) extension << 32;
	*accumulator = (uint64_t) sx36(value);
}

static void mov_imm_register(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint16_t value = instruction->expansion;
	uint8_t reg = instruction->register_code;

	switch (reg) {
		case 0: case 1: case 2: case 3: case 4: case 5:
			s->r[reg] = value;
			break;
		case 6:
			s->r[7] = value;
			break;
		case 7:
			s->y[0] = value;
			break;
		case 8: {
			uint8_t limit = value >> 5 & 1U;
			s->sat = value & 1U;
			s->ie = value >> 1 & 1U;
			s->interrupt_mask = (s->interrupt_mask & 4U) | (value >> 2 & 3U);
			s->fr = value >> 4 & 1U;
			s->flm = limit;
			s->fvl = limit;
			s->fe = value >> 6 & 1U;
			s->fc0 = value >> 7 & 1U;
			s->fv = value >> 8 & 1U;
			s->fn = value >> 9 & 1U;
			s->fm = value >> 10 & 1U;
			s->fz = value >> 11 & 1U;
			accumulator_extension(&s->a[0], value >> 12);
			break;
		}
		case 9:
			s->page = value & 0xFFU;
			s->product_shift = value >> 10 & 3U;
			accumulator_extension(&s->a[1], value >> 12);
			break;
		case 10:
			if (s->modulo_enable != (value & 0x3FU)) {	/* el71-native: unchanged -> same table */
				s->modulo_enable = value & 0x3FU;
				teak_update_modulo_steps(s);
			}
			s->interrupt_mask = (s->interrupt_mask & 3U) | (value >> 4 & 4U);
			s->s = value >> 7 & 1U;
			s->ou[0] = value >> 8 & 1U;
			s->ou[1] = value >> 9 & 1U;
			break;
		case 11:
			reg_write(x, reg, value);
			break;
		case 12:
			break;
		case 13:
			s->sp = value;
			break;
		case 14:
			s->stepi = value & 0x7FU;
			s->modi = value >> 7;
			teak_update_modulo_steps_group(s, false);
			break;
		case 15:
			s->stepj = value & 0x7FU;
			s->modj = value >> 7;
			teak_update_modulo_steps_group(s, true);
			break;
		case 16: case 17: case 18: case 19:
			mov_reg_write(x, reg, value);
			break;
		case 20: case 21: case 22: case 23:
			s->extension[reg - 20] = value;
			break;
		case 24: case 25: case 26: case 27: case 28: case 29:
			mov_imm_accumulator(s, reg, value);
			break;
		case 30:
			mov_reg_write(x, reg, value);
			break;
		case 31:
			s->shift_value = value;
			break;
		default:
			g_assert_not_reached();
	}
}

static void movr_full(teak_state_t *s, const teak_insn_t *instruction, uint64_t value) {
	bool b_destination = instruction->opcode == TEAK_OP_MOVR_RN_HIGH && instruction->destination_accumulator < 2;
	uint64_t result;

	value &= TEAK_ACCUMULATOR_MASK;
	result = value + 0x8000;
	add_sub_flags(s, value, 0x8000, result, false);
	result = (uint64_t) sx36(result & TEAK_ACCUMULATOR_MASK);
	flags64(s, result);
	if (b_destination) {
		*ab(s, instruction->destination_accumulator) = s->b[1];
		return;
	}
	*ab(s, instruction->destination_accumulator) = result;
}

static void movr_16(teak_state_t *s, const teak_insn_t *instruction, uint16_t value) {
	uint32_t result = (uint32_t) value + 0x8000;
	uint64_t accumulator;

	s->fc0 = (result >> 16) & 1U;
	s->fv = 0;
	accumulator = result & 0xFFFFU;
	flags64(s, accumulator);
	*ab(s, instruction->destination_accumulator) = accumulator;
}

static uint16_t movp_accumulator_low_read(ix_t *x, const teak_insn_t *instruction) {
	uint16_t address = (uint16_t) x->s->a[instruction->accumulator_index];
	return teak_program_read(x->core, address);
}

/* HELPER(teak_tcg_program_write) */
static void program_write(teak_tcg_core_t *core, uint32_t address, uint16_t value) {
	uint16_t previous = teak_program_read(core, address);
	bool should_invalidate = true;

	teak_program_write(core, address, value);
	if (teak_program_read(core, address) == previous)
		return;
	if (core->memory.program.should_invalidate != NULL)
		should_invalidate = core->memory.program.should_invalidate(core->memory.program.opaque, address);
	(void) should_invalidate;
	/* the decode cache is keyed by program context, not compiled per mode: always drop the stale word */
	teak_tcg_invalidate_program(core, address);
}

static uint16_t shifted_product_low(const teak_state_t *state) {
	switch (state->product_shift) {
		case 1:
			return state->p[0] >> 1;
		case 2:
			return state->p[0] << 1;
		case 3:
			return state->p[0] << 2;
	}
	return state->p[0];
}

static void alb_accumulator(teak_state_t *state, teak_alb_operation_t operation, uint8_t index, uint16_t mask) {
	uint64_t value = state->a[index] & TEAK_ACCUMULATOR_MASK;
	uint64_t operand = ext16s(mask) & TEAK_ACCUMULATOR_MASK;
	uint64_t result;

	switch (operation) {
		case TEAK_ALB_SET:
			result = value | operand;
			break;
		case TEAK_ALB_RST:
			result = value & ~operand;
			break;
		case TEAK_ALB_CHNG:
			result = value ^ operand;
			break;
		case TEAK_ALB_ADDV:
			result = value + operand;
			state->fc0 = (result >> TEAK_ACCUMULATOR_BITS) & 1U;
			break;
		case TEAK_ALB_CMPV:
		case TEAK_ALB_SUBV:
			result = value - operand;
			state->fc0 = (result >> TEAK_ACCUMULATOR_BITS) & 1U;
			break;
		case TEAK_ALB_TST0:
			state->fz = (value & mask) == 0;
			return;
		case TEAK_ALB_TST1:
			state->fz = (value & mask) == mask;
			return;
		default:
			g_assert_not_reached();
	}
	state->fz = (result & 0xFFFFU) == 0;
	state->fm = (result >> 15) & 1U;
	if (operation != TEAK_ALB_CMPV)
		state->a[index] = (uint64_t) sx36(result);
}

static void alb_register(ix_t *x, const teak_insn_t *instruction) {
	teak_state_t *s = x->s;
	uint8_t reg = instruction->register_code;
	teak_alb_operation_t op = instruction->alb_operation;
	uint16_t mask = instruction->expansion;
	bool plain = reg <= 7 || reg == 13;
	bool half = (reg >= 16 && reg <= 19) || (reg >= 26 && reg <= 29);

	if (plain || half) {
		/* tcg_emit_inline_alb_register (same flags as tcg_alb_result except cmpv/subv's C) */
		uint32_t value = tcg_read_register(x->core, s, reg);
		uint32_t result;

		switch (op) {
			case TEAK_ALB_SET:
				result = value | mask;
				break;
			case TEAK_ALB_RST:
				result = value & (uint16_t) ~mask;
				break;
			case TEAK_ALB_CHNG:
				result = value ^ mask;
				break;
			case TEAK_ALB_ADDV:
				result = value + mask;
				s->fc0 = (uint8_t) (result >> 16);
				result &= 0xFFFFU;
				break;
			case TEAK_ALB_TST0:
				s->fz = (value & mask) == 0;
				return;
			case TEAK_ALB_TST1:
				s->fz = (value & mask) == mask;
				return;
			case TEAK_ALB_CMPV:
			case TEAK_ALB_SUBV:
				s->fc0 = value < mask;
				result = (value - mask) & 0xFFFFU;
				break;
			default:
				g_assert_not_reached();
		}
		s->fz = result == 0;
		s->fm = (uint8_t) (result >> 15);
		if (!tcg_alb_modifies_operand(op))
			return;
		if (plain) {
			if (reg == 13)
				s->sp = result;
			else
				*rn_old(s, reg) = result;
		}
		if (half) {
			bool high = reg < 18 || reg >= 28;
			uint64_t *accumulator = reg < 20 ? &s->b[reg & 1U] : &s->a[reg & 1U];
			uint64_t a = *accumulator;
			if (high)
				a = (a & ~0xFFFF0000ULL) | (uint64_t) result << 16;
			else
				a = (a & ~0xFFFFULL) | result;
			*accumulator = (uint64_t) sx36(a);
		}
		return;
	}

	/* HELPER(teak_tcg_alb_register) */
	if (reg == 24 || reg == 25) {
		alb_accumulator(s, op, reg & 1U, mask);
		return;
	}
	{
		uint16_t value = reg == 11 ? shifted_product_low(s) : tcg_read_register(x->core, s, reg);
		uint16_t result = tcg_alb_result(s, op, value, mask);

		if (tcg_alb_modifies_operand(op))
			tcg_write_register(x->core, s, reg, result);
	}
}

/* ------------------------------------------------------------------------------------------------ control */
static void repeat_resume(teak_state_t *s, uint32_t return_pc) {
	if (!s->repeat_suspended)
		return;
	if (return_pc != s->suspended_repeat_pc)
		return;
	s->repc = s->suspended_repc;
	s->repeat_active = 1;
	s->repeat_suspended = 0;
}

static void interrupt_return_state(teak_state_t *s, uint32_t return_pc) {
	uint8_t trap_active = s->trap_active;
	uint8_t nmi_active = s->nmi_active;

	repeat_resume(s, return_pc);
	s->trap_active = 0;
	s->nmi_active = 0;
	if (trap_active)
		return;
	s->ie = 1;
	if (nmi_active)
		return;
	qatomic_set(&s->maskable_interrupt_active, 0);
}

static void block_repeat(teak_state_t *s, const teak_insn_t *instruction, uint16_t count) {
	uint8_t bcn = (s->bcn + 1) & TEAK_BLOCK_REPEAT_COUNTER_MASK;
	uint8_t slot = teak_block_repeat_slot(bcn);

	if (bcn != 0 && bcn <= TEAK_BLOCK_REPEAT_LEVELS) {
		s->block_repeat_start[slot] = insn_end(instruction);
		s->block_repeat_end[slot] = instruction->branch_target;
	}
	s->block_repeat_lc[slot] = count;
	s->lp = 1;
	s->bcn = bcn;
}

static void do_break(teak_state_t *s) {
	if (!s->lp)
		return;
	s->bcn = (s->bcn - 1) & TEAK_BLOCK_REPEAT_COUNTER_MASK;
	s->lp = s->bcn != 0;
}

/* tcg_emit_instruction */
static void exec_insn(ix_t *x, const teak_insn_t *in) {
	teak_state_t *s = x->s;
	uint16_t next_pc = insn_end(in);

	switch (in->opcode) {
		case TEAK_OP_NOP:
			break;
		case TEAK_OP_EINT:
			s->ie = 1;
			break;
		case TEAK_OP_DINT:
			s->ie = 0;
			break;
		case TEAK_OP_CONTEXT_STORE:
			tcg_context_store(s);
			break;
		case TEAK_OP_CONTEXT_RESTORE:
			tcg_context_restore(s);
			break;
		case TEAK_OP_LOAD_PAGE:
			s->page = (uint8_t) in->immediate;
			break;
		case TEAK_OP_LOAD_STEPI:
			s->stepi = (uint8_t) in->immediate;
			teak_update_modulo_steps_group(s, false);
			break;
		case TEAK_OP_LOAD_STEPJ:
			s->stepj = (uint8_t) in->immediate;
			teak_update_modulo_steps_group(s, true);
			break;
		case TEAK_OP_LOAD_MODI:
			s->modi = in->immediate;
			teak_update_modulo_steps_group(s, false);
			break;
		case TEAK_OP_LOAD_MODJ:
			s->modj = in->immediate;
			teak_update_modulo_steps_group(s, true);
			break;
		case TEAK_OP_LOAD_PRODUCT_SHIFT:
			s->product_shift = (uint8_t) in->immediate;
			break;
		case TEAK_OP_SHIFT_IMMEDIATE:
			shift_immediate(s, in);
			break;
		case TEAK_OP_SHIFT_CONDITIONAL:
			if (cond_true(s, in->condition))
				shift_by_value(s, in->source_accumulator, in->destination_accumulator);
			break;
		case TEAK_OP_MULTIPLY_IMMEDIATE:
			multiply_operation(s, in, in->multiply_operation, (uint16_t) (int16_t) (int8_t) in->immediate);
			break;
		case TEAK_OP_MULTIPLY_DATA_IMM8: {
			uint16_t xv = dread(x, imm8_address(s, in->memory_address));
			multiply_operation(s, in, in->multiply_operation, xv);
			break;
		}
		case TEAK_OP_MULTIPLY_DUAL_RN: {
			uint16_t ya = rn_address(s, in->y_address_register, in->y_step, false);
			uint16_t xa = rn_address(s, in->address_register, in->step, false);
			uint16_t yv = dread_space(x, ya, TEAK_DATA_SPACE_Y);
			uint16_t xv = dread_space(x, xa, TEAK_DATA_SPACE_XZ);
			s->y[0] = yv;
			multiply_operation(s, in, in->multiply_operation, xv);
			break;
		}
		case TEAK_OP_MULTIPLY_RN_IMMEDIATE: {
			uint16_t a = rn_address(s, in->address_register, in->step, in->disable_modulo);
			s->y[0] = dread(x, a);
			multiply_operation(s, in, in->multiply_operation, in->expansion);
			break;
		}
		case TEAK_OP_MULTIPLY_REGISTER:
			multiply_operation(s, in, in->multiply_operation, mov_reg_read(x, in, in->register_code));
			break;
		case TEAK_OP_MULTIPLY_RN_STEP: {
			uint16_t a = rn_address(s, in->address_register, in->step, in->disable_modulo);
			multiply_operation(s, in, in->multiply_operation, dread(x, a));
			break;
		}
		case TEAK_OP_MODIFY_RN:
			modify_rn(s, in);
			break;
		case TEAK_OP_TSTB_IMM8:
			s->fz = (dread(x, imm8_address(s, in->memory_address)) >> in->bit_index) & 1U;
			break;
		case TEAK_OP_TSTB_RN_STEP: {
			uint16_t a = rn_address(s, in->address_register, in->step, in->disable_modulo);
			s->fz = (dread(x, a) >> in->bit_index) & 1U;
			break;
		}
		case TEAK_OP_TSTB_REGISTER: {
			uint32_t value;
			if (in->register_code == 11)
				value = (uint32_t) shifted_product(s);
			else if (in->register_code == 24)
				value = s->r[6];
			else
				value = reg_read(x, in, in->register_code);
			s->fz = (value >> in->bit_index) & 1U;
			break;
		}
		case TEAK_OP_MOV_DATA_IMM8_REGISTER:
			mov_reg_write(x, in->register_code, dread(x, imm8_address(s, in->memory_address)));
			break;
		case TEAK_OP_MOV_DATA_IMM8_ACCUMULATOR: {
			uint64_t v = ext16s(dread(x, imm8_address(s, in->memory_address)));
			flags64(s, v);
			*ab(s, in->destination_accumulator) = v;
			break;
		}
		case TEAK_OP_MOV_DATA_IMM8_ACCUMULATOR_HIGH_EU: {
			uint16_t value = dread(x, imm8_address(s, in->memory_address));
			uint64_t v = (uint64_t) value << 16 | (s->a[in->accumulator_index] & 0xF00000000ULL);
			v = (uint64_t) sx36(v);
			flags64(s, v);
			s->a[in->accumulator_index] = v;
			break;
		}
		case TEAK_OP_MOV_REGISTER_DATA_IMM8: {
			uint16_t a = imm8_address(s, in->memory_address);
			dwrite(x, a, mov_reg_read(x, in, in->register_code));
			break;
		}
		case TEAK_OP_MOV_DATA_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_MOV_DATA_R7_OFFSET16_ACCUMULATOR: {
			uint64_t v = ext16s(dread(x, r7_address(s, in->memory_offset)));
			flags64(s, v);
			s->a[in->accumulator_index] = v;
			break;
		}
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET7:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET16: {
			uint16_t a = r7_address(s, in->memory_offset);
			dwrite(x, a, tcg_mov_read_register(x->core, s, 26 + in->accumulator_index));
			break;
		}
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
			mov_data_rn_step_register(x, in);
			break;
		case TEAK_OP_MOV_REGISTER_DATA_RN_STEP:
			mov_register_data_rn_step(x, in);
			break;
		case TEAK_OP_MOV_DATA_RN_STEP_B_ACCUMULATOR: {
			uint16_t a = rn_address(s, in->address_register, in->step, in->disable_modulo);
			uint64_t v = ext16s(dread(x, a));
			flags64(s, v);
			s->b[in->accumulator_index] = v;
			break;
		}
		case TEAK_OP_MOV_IMM_ICR:
			s->nonmaskable_context = in->immediate & 1U;
			s->interrupt_context = in->immediate >> 1 & 7U;
			if ((in->immediate & 0x10U) != 0) {
				s->lp = 0;
				s->bcn = 0;
			}
			break;
		case TEAK_OP_MOV_IMM8_ACCUMULATOR_LOW:
			mov_imm_accumulator(s, 26 + in->accumulator_index, in->immediate);
			break;
		case TEAK_OP_MOV_DATA_IMM16_ACCUMULATOR: {
			uint64_t v = ext16s(dread(x, in->expansion));
			flags64(s, v);
			s->a[in->accumulator_index] = v;
			break;
		}
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_IMM16: {
			uint64_t v = s->a[in->accumulator_index];
			saturate(s, &v, s->sat);
			dwrite(x, in->expansion, (uint16_t) v);
			break;
		}
		case TEAK_OP_MOVP_ACCUMULATOR_LOW_REGISTER:
			if (in->destination_register_code == 12)
				break;
			mov_reg_write(x, in->destination_register_code, movp_accumulator_low_read(x, in));
			break;
		case TEAK_OP_MOVP_RN_RN: {
			uint16_t sa = rn_address(s, in->address_register, in->step, false);
			uint16_t da = rn_address(s, in->destination_register_code, in->y_step, false);
			dwrite(x, da, teak_program_read(x->core, sa));
			break;
		}
		case TEAK_OP_MOVD_RN_RN: {
			uint16_t sa = rn_address(s, in->address_register, in->step, false);
			uint16_t da = rn_address(s, in->destination_register_code, in->y_step, false);
			program_write(x->core, da, dread(x, sa));
			break;
		}
		case TEAK_OP_MOVS_REGISTER:
			shift_bus(s, ext16s(reg_read(x, in, in->register_code)) & TEAK_ACCUMULATOR_MASK,
				(int16_t) s->shift_value, in->destination_accumulator);
			break;
		case TEAK_OP_MOVS_RN_STEP: {
			uint16_t a = rn_address(s, in->address_register, in->step, false);
			uint16_t v = dread(x, a);
			shift_bus(s, ext16s(v) & TEAK_ACCUMULATOR_MASK, (int16_t) s->shift_value, in->destination_accumulator);
			break;
		}
		case TEAK_OP_MOVS_DATA_IMM8: {
			uint16_t v = dread(x, imm8_address(s, in->memory_address));
			shift_bus(s, ext16s(v) & TEAK_ACCUMULATOR_MASK, (int16_t) s->shift_value, in->destination_accumulator);
			break;
		}
		case TEAK_OP_MOVSI_REGISTER:
			shift_bus(s, ext16s(*rn_old(s, in->register_code)) & TEAK_ACCUMULATOR_MASK, (int16_t) in->shift,
				in->destination_accumulator);
			break;
		case TEAK_OP_MOVR_REGISTER:
			if (in->register_code == 11)
				movr_full(s, in, shifted_product(s));
			else if (in->register_code == 24 || in->register_code == 25)
				movr_full(s, in, s->a[in->register_code & 1U]);
			else
				movr_16(s, in, reg_read(x, in, in->register_code));
			break;
		case TEAK_OP_MOVR_RN_STEP: {
			uint16_t a = rn_address(s, in->address_register, in->step, false);
			movr_16(s, in, dread(x, a));
			break;
		}
		case TEAK_OP_MOVR_RN_HIGH: {
			uint16_t a = rn_address(s, in->address_register, in->step, false);
			movr_full(s, in, ext16s(dread(x, a)) << 16);
			break;
		}
		case TEAK_OP_MOVR_B_ACCUMULATOR:
			movr_full(s, in, s->b[in->source_accumulator]);
			break;
		case TEAK_OP_ALB_DATA_IMM8:
			alb_memory(x, imm8_address(s, in->memory_address), in->expansion, in->alb_operation);
			break;
		case TEAK_OP_ALB_RN_STEP: {
			uint16_t a = rn_address(s, in->address_register, in->step, false);
			alb_memory(x, a, in->expansion, in->alb_operation);
			break;
		}
		case TEAK_OP_ALB_REGISTER:
			if (in->register_code != 12) {
				alb_register(x, in);
				break;
			}
			{
				uint16_t result = tcg_alb_result(s, in->alb_operation, next_pc, in->expansion);
				if (tcg_alb_modifies_operand(in->alb_operation)) {
					s->pc = result;
					s->exit_reason = TEAK_EXIT_BRANCH;
					return;
				}
			}
			break;
		case TEAK_OP_ALU_IMMEDIATE_ACCUMULATOR:
			alu_immediate_accumulator(s, in);
			break;
		case TEAK_OP_ALU_DATA_IMM8_ACCUMULATOR:
			alu_value16(s, in, dread(x, imm8_address(s, in->memory_address)));
			break;
		case TEAK_OP_ALU_DATA_IMM16_ACCUMULATOR:
			alu_value16(s, in, dread(x, in->expansion));
			break;
		case TEAK_OP_ALU_R7_OFFSET7_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET16_ACCUMULATOR:
			alu_value16(s, in, dread(x, r7_address(s, in->memory_offset)));
			break;
		case TEAK_OP_ALU_RN_STEP_ACCUMULATOR: {
			uint16_t a = rn_address(s, in->address_register, in->step, in->disable_modulo);
			alu_value16(s, in, dread(x, a));
			break;
		}
		case TEAK_OP_ALU_REGISTER_ACCUMULATOR:
			alu_register_accumulator(x, in);
			break;
		case TEAK_OP_TEST_ACCUMULATOR_DATA_IMM8: {
			uint16_t accumulator = (uint16_t) s->a[in->accumulator_index];
			uint16_t operand = dread(x, imm8_address(s, in->memory_address));
			if (in->accumulator_test == TEAK_ACCUMULATOR_TST1)
				operand = ~operand;
			s->fz = (accumulator & operand) == 0;
			break;
		}
		case TEAK_OP_MOV_IMM_REGISTER:
			mov_imm_register(x, in);
			break;
		case TEAK_OP_MOV_IMM_B_ACCUMULATOR:
			mov_b_accumulator(s, in->accumulator_index, in->expansion);
			break;
		case TEAK_OP_MOV_SHORT_REGISTER:
			mov_reg_write(x, in->register_code, in->immediate);
			break;
		case TEAK_OP_MOV_ACCUMULATOR_ACCUMULATOR: {
			uint64_t v = *ab(s, in->source_accumulator);
			flags64(s, v);
			*ab(s, in->destination_accumulator) = v;
			break;
		}
		case TEAK_OP_MOV_ACCUMULATOR_LOW_SPECIAL: {
			static const uint8_t low_registers[] = { 18, 19, 26, 27 };
			uint16_t v = tcg_mov_read_register(x->core, s, low_registers[in->source_accumulator]);
			tcg_write_special_register(s, in->special_register, v);
			break;
		}
		case TEAK_OP_MOV_SPECIAL_ACCUMULATOR: {
			uint64_t v = ext16s(tcg_read_special_register(s, in->special_register));
			flags64(s, v);
			*ab(s, in->destination_accumulator) = v;
			break;
		}
		case TEAK_OP_MOV_MIXP_REGISTER:
			if (in->destination_register_code == 12)
				break;
			mov_reg_write(x, in->destination_register_code, s->mixp);
			break;
		case TEAK_OP_MOV_REGISTER_MIXP:
		case TEAK_OP_MOV_REGISTER_ICR:
			tcg_write_special_register(s, in->special_register, mov_reg_read(x, in, in->register_code));
			break;
		case TEAK_OP_MODA4_ACCUMULATOR:
		case TEAK_OP_MODB3_ACCUMULATOR:
			if (cond_true(s, in->condition))
				modify_accumulator(s, in);
			break;
		case TEAK_OP_LIMIT_ACCUMULATOR:
			limit_accumulator(s, in);
			break;
		case TEAK_OP_EXPONENT:
			exponent(x, in);
			break;
		case TEAK_OP_DIVISION_STEP:
			division_step(x, in);
			break;
		case TEAK_OP_NORMALIZE:
			normalize(s, in);
			break;
		case TEAK_OP_SWAP_ACCUMULATORS:
			swap_accumulators(s, in);
			break;
		case TEAK_OP_BANK_EXCHANGE:
			bank_exchange(s, in);
			break;
		case TEAK_OP_TRAP:
			push_value(x, next_pc);
			s->dvm = next_pc;
			s->trap_active = 1;
			s->pc = 2;
			s->exit_reason = TEAK_EXIT_INTERRUPT;
			return;
		case TEAK_OP_MINIMUM_MAXIMUM:
			minimum_maximum(x, in);
			break;
		case TEAK_OP_PUSH_IMMEDIATE:
			push_value(x, in->expansion);
			break;
		case TEAK_OP_PUSH_REGISTER:
			push_value(x, mov_reg_read(x, in, in->register_code));
			break;
		case TEAK_OP_POP_REGISTER:
			if (in->register_code != 12) {
				uint16_t v = pop_value(x);
				uint8_t reg = in->register_code;
				if (reg == 13)
					break;
				if (is_acc_reg(reg))
					mov_reg_write(x, reg, v);
				else
					reg_write(x, reg, v);
			}
			break;
		case TEAK_OP_REPEAT_IMMEDIATE:
			s->repc = in->immediate;
			s->repeat_active = 1;
			break;
		case TEAK_OP_REPEAT_REGISTER:
			s->repc = reg_read(x, in, in->register_code);
			s->repeat_active = 1;
			break;
		case TEAK_OP_BLOCK_REPEAT_IMMEDIATE:
			block_repeat(s, in, in->immediate);
			break;
		case TEAK_OP_BLOCK_REPEAT_REGISTER:
			block_repeat(s, in, reg_read(x, in, in->register_code));
			break;
		case TEAK_OP_BREAK:
			do_break(s);
			break;
		case TEAK_OP_MOV_STACK_REGISTER:
			if (in->register_code != 12)
				mov_reg_write(x, in->register_code, dread(x, s->sp));
			break;
		case TEAK_OP_MOV_REGISTER_REGISTER:
			mov_register_register(x, in);
			break;
		case TEAK_OP_MOV_REGISTER_B_ACCUMULATOR:
			mov_register_b_accumulator(x, in);
			break;
		case TEAK_OP_BRANCH_ABSOLUTE:
		case TEAK_OP_BRANCH_RELATIVE:
		case TEAK_OP_CALL_ABSOLUTE:
		case TEAK_OP_CALL_RELATIVE: {
			bool call = in->opcode == TEAK_OP_CALL_ABSOLUTE || in->opcode == TEAK_OP_CALL_RELATIVE;
			if (cond_true(s, in->condition)) {
				if (call)
					push_pc(x, next_pc);
				s->pc = in->branch_target;
				s->exit_reason = TEAK_EXIT_BRANCH;
			} else {
				s->pc = next_pc;
				s->exit_reason = TEAK_EXIT_NONE;
			}
			return;
		}
		case TEAK_OP_CALL_ACCUMULATOR:
			push_pc(x, next_pc);
			s->pc = (uint16_t) s->a[in->accumulator_index];
			s->exit_reason = TEAK_EXIT_BRANCH;
			return;
		case TEAK_OP_RETURN:
		case TEAK_OP_RETURN_INTERRUPT:
		case TEAK_OP_RETURN_STACK: {
			bool enable_interrupt = in->opcode == TEAK_OP_RETURN_INTERRUPT;
			bool restore_context = enable_interrupt && in->context_switch;
			uint16_t stack_adjust = in->opcode == TEAK_OP_RETURN_STACK ? in->immediate : 0;

			if (cond_true(s, in->condition)) {
				uint32_t target = pop_pc(x, stack_adjust);
				s->pc = target;
				if (enable_interrupt)
					interrupt_return_state(s, target);
				if (restore_context)
					tcg_context_restore(s);
				s->exit_reason = TEAK_EXIT_BRANCH;
			} else {
				s->pc = next_pc;
				s->exit_reason = TEAK_EXIT_NONE;
			}
			return;
		}
		case TEAK_OP_DELAYED_RETURN:
		case TEAK_OP_DELAYED_RETURN_INTERRUPT:
			break;
		default:
			g_assert_not_reached();
	}
	s->pc = next_pc;
}

/* ------------------------------------------------------------------------------------------------ blocks (tcg_decode_block) */
typedef struct iblock_t {
	uint32_t pc;
	uint16_t words;
	uint16_t instruction_count;
	bool repeat_resume;
	bool ends_block_repeat;
	bool breaks_at_block_repeat_end;
	bool splits_block_repeat_end;
	bool splits_delayed_return_slot;
	bool fetch_split;
	uint32_t fetch_split_target;
	uint8_t block_repeat_slot;
	uint16_t block_repeat_start;
	teak_insn_t block_repeat_loop_instruction;
	teak_insn_t fetch_split_instruction;
	const teak_insn_t *instructions[TEAK_TCG_MAX_BLOCK_INSTRUCTIONS];
	uint8_t iflags[TEAK_TCG_MAX_BLOCK_INSTRUCTIONS];	/* el71-native: IF_* per instruction, set by prepare_block */
	bool simple;	/* el71-native: no repeat / transfer / split / break / fetch split: straight-line fast loop */
} iblock_t;
#define IF_TRANSFER	1	/* tcg_delayed_transfer_cycles() != 0 */
#define IF_REPEAT	2	/* tcg_is_repeat() */
#define IF_WRITE	4	/* tcg_may_write_data() */

static bool tcg_block_repeat_setup_valid(const teak_tcg_core_t *core, const teak_insn_t *instruction) {
	if (instruction->opcode != TEAK_OP_BLOCK_REPEAT_REGISTER)
		return true;
	return !(core->state.lp && instruction->register_code == 30);
}

static uint32_t tcg_active_block_repeat_end(const teak_state_t *state) {
	return state->block_repeat_end[teak_block_repeat_slot(state->bcn)];
}

static bool tcg_active_block_repeat_instruction_valid(const teak_tcg_core_t *core, const teak_insn_t *instruction) {
	uint8_t slot = teak_block_repeat_slot(core->state.bcn);
	uint32_t active_start = core->state.block_repeat_start[slot];
	uint32_t active_end = core->state.block_repeat_end[slot];

	if (instruction->address < active_start || instruction->address > active_end)
		return true;
	if (tcg_is_repeat(instruction) && instruction->address + 1 >= active_end)
		return false;
	if (tcg_is_block_repeat(instruction) && instruction->address + 1 >= active_end)
		return false;
	return true;
}

static bool tcg_is_interrupt_status_write(const teak_insn_t *instruction) {
	uint8_t register_code;

	switch (instruction->opcode) {
		case TEAK_OP_EINT:
			return true;
		case TEAK_OP_MOV_REGISTER_REGISTER:
		case TEAK_OP_MOVP_ACCUMULATOR_LOW_REGISTER:
		case TEAK_OP_MOV_MIXP_REGISTER:
			register_code = instruction->destination_register_code;
			break;
		case TEAK_OP_MOV_IMM_REGISTER:
		case TEAK_OP_MOV_DATA_IMM8_REGISTER:
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
		case TEAK_OP_MOV_STACK_REGISTER:
		case TEAK_OP_POP_REGISTER:
			register_code = instruction->register_code;
			break;
		case TEAK_OP_ALB_REGISTER:
			if (!tcg_alb_modifies_operand(instruction->alb_operation))
				return false;
			register_code = instruction->register_code;
			break;
		default:
			return false;
	}
	return register_code == 8 || register_code == 10;
}

static uint8_t tcg_interrupt_status_delay(const teak_insn_t *instruction) {
	switch (instruction->opcode) {
		case TEAK_OP_EINT:
			return 0;
		case TEAK_OP_MOV_IMM_REGISTER:
			return 1;
		default:
			return 2;
	}
}

static bool tcg_may_write_data(const teak_insn_t *instruction) {
	switch (instruction->opcode) {
		case TEAK_OP_ALB_DATA_IMM8:
		case TEAK_OP_ALB_RN_STEP:
		case TEAK_OP_MOV_REGISTER_DATA_IMM8:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET7:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_R7_OFFSET16:
		case TEAK_OP_MOV_REGISTER_DATA_RN_STEP:
		case TEAK_OP_MOV_ACCUMULATOR_LOW_DATA_IMM16:
		case TEAK_OP_MOVP_RN_RN:
		case TEAK_OP_PUSH_IMMEDIATE:
		case TEAK_OP_PUSH_REGISTER:
			return true;
		default:
			return false;
	}
}

static bool tcg_is_split_block_repeat_end(const teak_tcg_core_t *core, const teak_insn_t *instruction) {
	if (!core->state.lp || instruction->words != 2)
		return false;
	return instruction->address == tcg_active_block_repeat_end(&core->state);
}

static bool decode_block(teak_tcg_core_t *core, iblock_t *block) {
	uint16_t address;
	uint8_t delayed_transfer_cycles = 0;
	uint8_t interrupt_sample_delay = 0;
	bool repeat_pending = core->state.repeat_active;
	bool movd_next_fetched = false;

	block->pc = core->state.pc;
	block->words = 0;
	block->instruction_count = 0;
	block->repeat_resume = repeat_pending;
	block->ends_block_repeat = false;
	block->breaks_at_block_repeat_end = false;
	block->splits_block_repeat_end = false;
	block->splits_delayed_return_slot = false;
	block->fetch_split = false;

	if (core->state.fetch_split_pending) {
		uint16_t target = core->state.fetch_split_target;
		if (!teak_decode_with_expansion_address(core, block->pc, target, &block->fetch_split_instruction)) {
			core->translation_error_address = block->pc;
			core->translation_error = TEAK_TRANSLATION_ERROR_DECODE;
			return false;
		}
		block->instructions[0] = &block->fetch_split_instruction;
		block->instruction_count = 1;
		block->words = block->fetch_split_instruction.words;
		block->fetch_split = true;
		block->fetch_split_target = target;
		return true;
	}
	address = block->pc;

	while (block->instruction_count < TEAK_TCG_MAX_BLOCK_INSTRUCTIONS) {
		uint16_t instruction_index = block->instruction_count;
		const teak_insn_t *instruction;
		uint32_t instruction_end;
		uint8_t transfer_cycles;
		uint8_t delay_slot_cycles;

		instruction = ic_decode(core, address);
		if (instruction == NULL) {
			core->translation_error_address = address;
			core->translation_error = TEAK_TRANSLATION_ERROR_DECODE;
			break;
		}
		if (movd_next_fetched && tcg_is_loop_control(instruction))
			break;
		if (core->state.lp && !tcg_active_block_repeat_instruction_valid(core, instruction)) {
			core->translation_error_address = instruction->address;
			core->translation_error = TEAK_TRANSLATION_ERROR_BLOCK_REPEAT_BODY;
			return false;
		}
		if (tcg_is_repeat(instruction) && instruction_index != 0)
			break;
		if (tcg_is_block_repeat(instruction) && instruction_index != 0)
			break;
		if (repeat_pending && !tcg_can_repeat(instruction)) {
			core->translation_error_address = instruction->address;
			core->translation_error = TEAK_TRANSLATION_ERROR_REPEAT;
			return false;
		}
		if (tcg_is_block_repeat(instruction) && !tcg_block_repeat_setup_valid(core, instruction)) {
			core->translation_error_address = instruction->address;
			core->translation_error = TEAK_TRANSLATION_ERROR_BLOCK_REPEAT_SETUP;
			return false;
		}
		transfer_cycles = tcg_delayed_transfer_cycles(instruction);
		if (transfer_cycles != 0 && instruction_index != 0)
			break;
		delay_slot_cycles = tcg_delay_slot_cycles(instruction);
		bool delayed_return = delayed_transfer_cycles != 0 && tcg_is_delayed_return(block->instructions[0]);
		bool slot_overrun = delayed_transfer_cycles != 0 && delay_slot_cycles > delayed_transfer_cycles &&
			block->instruction_count > 1;
		if (slot_overrun && !delayed_return)
			return true;
		if (slot_overrun && instruction->words == 2) {
			block->splits_delayed_return_slot = true;
			return true;
		}
		if (delayed_transfer_cycles != 0 && delay_slot_cycles == 0) {
			core->translation_error_address = instruction->address;
			core->translation_error = TEAK_TRANSLATION_ERROR_DELAY_SLOT;
			return false;
		}
		if (delayed_transfer_cycles != 0 && delay_slot_cycles > delayed_transfer_cycles && !delayed_return) {
			core->translation_error_address = instruction->address;
			core->translation_error = TEAK_TRANSLATION_ERROR_DELAY_SLOT;
			return false;
		}

		block->instructions[block->instruction_count++] = instruction;
		block->words += instruction->words;
		address += instruction->words;
		instruction_end = instruction->address + instruction->words - 1;

		if (delayed_transfer_cycles != 0) {
			delayed_transfer_cycles -= MIN(delay_slot_cycles, delayed_transfer_cycles);
			if (delayed_transfer_cycles == 0)
				return true;
			continue;
		}
		if (repeat_pending)
			return true;
		if (tcg_is_repeat(instruction)) {
			repeat_pending = true;
			continue;
		}
		if (transfer_cycles != 0) {
			delayed_transfer_cycles = transfer_cycles;
			continue;
		}
		if (tcg_is_split_block_repeat_end(core, instruction)) {
			uint8_t slot = teak_block_repeat_slot(core->state.bcn);
			uint16_t start = core->state.block_repeat_start[slot];
			bool decoded = teak_decode_with_expansion_address(core, instruction->address, start,
				&block->block_repeat_loop_instruction);
			g_assert(decoded);
			block->splits_block_repeat_end = true;
			block->block_repeat_slot = slot;
			block->block_repeat_start = start;
			return true;
		}
		bool interrupt_sample_reached = false;
		if (interrupt_sample_delay != 0) {
			interrupt_sample_delay--;
			interrupt_sample_reached = interrupt_sample_delay == 0;
		}
		if (tcg_is_interrupt_status_write(instruction)) {
			interrupt_sample_delay = tcg_interrupt_status_delay(instruction);
			interrupt_sample_reached = interrupt_sample_delay == 0;
		}
		if (interrupt_sample_reached)
			return true;
		if (tcg_is_block_repeat(instruction))
			return true;
		if (instruction->opcode == TEAK_OP_BREAK)
			return true;
		if (core->state.lp && instruction_end == tcg_active_block_repeat_end(&core->state))
			return true;
		if (movd_next_fetched)
			return true;
		if (instruction->opcode == TEAK_OP_MOVD_RN_RN) {
			movd_next_fetched = true;
			continue;
		}
		if (tcg_is_loop_control(instruction))
			return true;
	}

	if (block->instruction_count == 0)
		return false;
	if (repeat_pending) {
		core->translation_error_address = address;
		core->translation_error = TEAK_TRANSLATION_ERROR_REPEAT;
		return false;
	}
	if (delayed_transfer_cycles != 0) {
		core->translation_error_address = address;
		core->translation_error = TEAK_TRANSLATION_ERROR_DELAY_SLOT;
		return false;
	}
	return true;
}

static bool block_has_block_repeat_end(const teak_tcg_core_t *core, const iblock_t *block) {
	const teak_insn_t *last = block->instructions[block->instruction_count - 1];

	if (!core->state.lp)
		return false;
	return last->address + last->words - 1 == tcg_active_block_repeat_end(&core->state);
}

static bool block_has_dynamic_cycles(const iblock_t *block) {
	return block->repeat_resume || tcg_is_repeat(block->instructions[0]);
}

static uint32_t block_cycles(teak_tcg_core_t *core, const iblock_t *block) {
	const teak_insn_t *instruction = block->instructions[0];
	uint32_t cycles = block->instruction_count;

	if (instruction->opcode == TEAK_OP_REPEAT_IMMEDIATE)
		cycles += instruction->immediate;
	if (instruction->opcode == TEAK_OP_REPEAT_REGISTER) {
		bool reads_pc = instruction->register_code == 12;
		cycles += reads_pc ? insn_end(instruction) :
			tcg_read_register(core, &core->state, instruction->register_code);
	}
	if (block->repeat_resume)
		cycles += core->state.repc;
	return cycles;
}

static uint32_t repeat_stop_repc(const teak_tcg_core_t *core, const iblock_t *block, uint32_t cycles,
	size_t max_cycles
) {
	if (!block_has_dynamic_cycles(block) || core->state.repeat_suspended)
		return 0;

	uint32_t setup_cycles = block->repeat_resume ? 0 : 1;
	uint32_t iterations = cycles - setup_cycles;
	size_t first_stop_iterations = block->repeat_resume ? 1 : 2;
	size_t stop_iterations = MAX(max_cycles - setup_cycles, first_stop_iterations);

	if (stop_iterations >= iterations)
		return 0;
	return iterations - (uint32_t) stop_iterations;
}

static void pop_block_repeat(teak_state_t *state) {
	if (!state->lp)
		return;
	state->bcn = (state->bcn - 1) & TEAK_BLOCK_REPEAT_COUNTER_MASK;
	state->lp = state->bcn != 0;
}

static void complete_block_repeat(teak_state_t *state) {
	if (!state->lp)
		return;

	uint8_t slot = teak_block_repeat_slot(state->bcn);
	uint16_t next = (uint16_t) (state->block_repeat_end[slot] + 1);
	if (state->pc != next)
		return;

	uint16_t *lc = &state->block_repeat_lc[slot];
	bool one_word_body = state->block_repeat_start[slot] == state->block_repeat_end[slot];
	if (*lc != 0) {
		(*lc)--;
		if (!one_word_body || *lc != 0) {
			state->pc = state->block_repeat_start[slot];
			return;
		}
	}
	pop_block_repeat(state);
}

static uint32_t delayed_transfer_target(ix_t *x, const teak_insn_t *in) {
	teak_state_t *s = x->s;

	if (tcg_is_delayed_return(in))
		return pop_pc(x, 0);
	switch (in->opcode) {
		case TEAK_OP_MOV_IMM_REGISTER:
			return in->expansion;
		case TEAK_OP_MOV_REGISTER_REGISTER:
			return mov_reg_read(x, in, in->register_code);
		case TEAK_OP_MOV_MIXP_REGISTER:
			return s->mixp;
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
			return dread(x, rn_address(s, in->address_register, in->step, false));
		case TEAK_OP_MOVP_ACCUMULATOR_LOW_REGISTER:
			return movp_accumulator_low_read(x, in);
		case TEAK_OP_POP_REGISTER:
			return pop_value(x);
		case TEAK_OP_MOV_STACK_REGISTER:
			return dread(x, s->sp);
		default:
			g_assert_not_reached();
	}
}

/* tcg_emit_block + the epilogue of HELPER(teak_tcg_chain) up to the request checks */
/* el71-native: optional per-block-start cycle histogram (EL71_DSP_PROF=1, dumped by dev/dsp_lle.c) */
uint32_t *teak_prof_cycles;
uint32_t teak_prof_ops[128 * 16];	/* el71-native: executed instructions by opcode * 16 + sub-operation (EL71_DSP_PROF) */
uint64_t teak_prof_blocks;
static unsigned teak_prof_op_key(const teak_insn_t *in) {
	unsigned sub = 0;
	switch (in->opcode) {
		case TEAK_OP_ALU_IMMEDIATE_ACCUMULATOR: case TEAK_OP_ALU_DATA_IMM8_ACCUMULATOR: case TEAK_OP_ALU_DATA_IMM16_ACCUMULATOR:
		case TEAK_OP_ALU_R7_OFFSET7_ACCUMULATOR: case TEAK_OP_ALU_R7_OFFSET16_ACCUMULATOR: case TEAK_OP_ALU_RN_STEP_ACCUMULATOR:
		case TEAK_OP_ALU_REGISTER_ACCUMULATOR:
			sub = in->alu_operation; break;
		case TEAK_OP_MULTIPLY_IMMEDIATE: case TEAK_OP_MULTIPLY_DATA_IMM8: case TEAK_OP_MULTIPLY_DUAL_RN:
		case TEAK_OP_MULTIPLY_RN_IMMEDIATE: case TEAK_OP_MULTIPLY_REGISTER: case TEAK_OP_MULTIPLY_RN_STEP:
			sub = in->multiply_operation; break;
		case TEAK_OP_MODA4_ACCUMULATOR: case TEAK_OP_MODB3_ACCUMULATOR:
			sub = in->moda_operation; break;
		default: break;
	}
	return (in->opcode & 127) * 16 + (sub & 15);
}

static void block_epilogue(teak_tcg_core_t *core, iblock_t *block);
static void execute_block(teak_tcg_core_t *core, iblock_t *block, size_t max_cycles) {
	teak_state_t *s = &core->state;
	ix_t x = { .core = core, .s = s };
	uint32_t cycles = block_cycles(core, block);
	uint32_t stop_repc;
	uint32_t target = 0;
	bool have_target = false;
	bool target_interrupt = false;
	bool repeat_pending = block->repeat_resume;
	uint32_t n = block->instruction_count;

	core->batch_iterations = 0;
	core->batch_block_cycles = cycles;
	core->batch_cycles_remaining = MAX(max_cycles, (size_t) cycles);
	stop_repc = repeat_stop_repc(core, block, cycles, max_cycles);
	core->repeat_stop_repc = stop_repc;

	if (block->simple) {
		/* el71-native fast loop: same effects as the general loop below for blocks without repeats, delayed
		 * transfers, splits, breaks and fetch splits */
		for (uint32_t i = 0; i < n; i++) {
			const teak_insn_t *in = block->instructions[i];
			x.pc = in->address;
			x.cycle = i;
			x.access = 0;
			exec_insn(&x, in);
			if (i + 1 == n && block->ends_block_repeat)
				s->block_repeat_end_reached = 1;
			if ((block->iflags[i] & IF_WRITE) && tj_requests(s)) {
				core->batch_block_cycles -= n - 1 - i;
				break;
			}
		}
		goto out;
	}
	for (uint32_t i = 0; i < n; i++) {
		const teak_insn_t *in = block->instructions[i];
		bool last = i + 1 == n;

		x.pc = in->address;
		x.cycle = i;
		x.access = 0;
		uint8_t fl = block->iflags[i];
		if (fl & IF_TRANSFER) {
			target = delayed_transfer_target(&x, in);
			have_target = true;
			target_interrupt = in->opcode == TEAK_OP_DELAYED_RETURN_INTERRUPT;
		}
		if (block->fetch_split) {
			s->fetch_split_pending = 0;
			exec_insn(&x, in);
			if (s->pc == insn_end(in))
				s->pc = (uint16_t) (block->fetch_split_target + 1);
		} else if (block->breaks_at_block_repeat_end && last) {
			s->block_repeat_break_pending = 1;
			s->pc = insn_end(in);
		} else if (block->splits_block_repeat_end && last) {
			uint16_t *lc = &s->block_repeat_lc[block->block_repeat_slot];
			if (*lc != 0) {
				(*lc)--;
				exec_insn(&x, &block->block_repeat_loop_instruction);
				if (s->pc == insn_end(in))
					s->pc = (uint16_t) (block->block_repeat_start + 1);
			} else {
				exec_insn(&x, in);
				do_break(s);
			}
		} else {
			exec_insn(&x, in);
		}
		if (block->ends_block_repeat && last)
			s->block_repeat_end_reached = 1;
		if (fl & IF_REPEAT) {
			repeat_pending = true;
			continue;
		}
		if (repeat_pending) {
			/* tcg_emit_repeat_end: the repeated instruction runs again at the same cycle offset */
			for (;;) {
				if (s->repc == 0) {
					s->repeat_active = 0;
					break;
				}
				s->repc--;
				if (s->repc >= stop_repc) {
					x.access = 0;
					exec_insn(&x, in);
					if (block->ends_block_repeat && last)
						s->block_repeat_end_reached = 1;
					continue;
				}
				core->batch_block_cycles -= (uint32_t) s->repc + 1;
				s->pc = in->address;
				goto out;
			}
			repeat_pending = false;
		}
		if (have_target && last) {
			if (block->splits_delayed_return_slot) {
				s->pc = insn_end(in);
				s->fetch_split_pending = 1;
				s->fetch_split_target = target;
			} else {
				s->pc = target;
			}
			if (target_interrupt)
				interrupt_return_state(s, target);
			s->exit_reason = TEAK_EXIT_BRANCH;
		}
		if ((fl & IF_WRITE) && !(have_target && !last)) {
			if (tj_requests(s)) {
				core->batch_block_cycles -= n - 1 - i;
				goto out;
			}
		}
	}
out:
	block_epilogue(core, block);
}

/* the end of execute_block (also run after a JIT-translated block) */
static void block_epilogue(teak_tcg_core_t *core, iblock_t *block) {
	teak_state_t *s = &core->state;
	uint32_t n = block->instruction_count;

	s->pc &= TEAK_PROGRAM_ADDRESS_MASK;
	core->jit_entries++;
	if (teak_prof_cycles != NULL) {
		teak_prof_cycles[(block->pc & 0xFFFF) | (block->pc >= 0xA000 ? (core->program_context & 3) << 16 : 0)] += core->batch_block_cycles;
		teak_prof_blocks++;
		for (uint32_t i = 0; i < n; i++)
			teak_prof_ops[teak_prof_op_key(block->instructions[i])]++;
		if (core->batch_block_cycles > n)
			teak_prof_ops[teak_prof_op_key(block->instructions[n - 1])] += core->batch_block_cycles - n;
	}

	/* HELPER(teak_tcg_chain) bookkeeping */
	core->last_block_cycles += core->batch_block_cycles + core->wait_cycles;
	core->wait_cycles = 0;
	if (s->block_repeat_end_reached) {
		s->block_repeat_end_reached = 0;
		complete_block_repeat(s);
	}
	if (s->block_repeat_break_pending) {
		s->block_repeat_break_pending = 0;
		pop_block_repeat(s);
	}
}

static void flush_cycles(teak_tcg_core_t *core) {
	uint32_t cycles = core->last_block_cycles > core->advanced_cycles ?
		core->last_block_cycles - core->advanced_cycles : 0;

	if (core->memory.advance_cycles != NULL && cycles != 0)
		core->memory.advance_cycles(core->memory.cycle_opaque, cycles);
	core->advanced_cycles = core->last_block_cycles;
}

static bool prepare_block(teak_tcg_core_t *core, iblock_t *block) {
	if (!decode_block(core, block))
		return false;
	block->ends_block_repeat = block_has_block_repeat_end(core, block);
	block->breaks_at_block_repeat_end = block->ends_block_repeat &&
		block->instructions[block->instruction_count - 1]->opcode == TEAK_OP_BREAK;
	for (uint32_t i = 0; i < block->instruction_count; i++) {
		const teak_insn_t *in = block->instructions[i];
		block->iflags[i] = (tcg_delayed_transfer_cycles(in) != 0 ? IF_TRANSFER : 0) |
			(tcg_is_repeat(in) ? IF_REPEAT : 0) | (tcg_may_write_data(in) ? IF_WRITE : 0);
	}
	block->simple = !block->fetch_split && !block->breaks_at_block_repeat_end && !block->splits_block_repeat_end &&
		!block->splits_delayed_return_slot && !block->repeat_resume;
	for (uint32_t i = 0; i < block->instruction_count; i++)
		if (block->iflags[i] & (IF_TRANSFER | IF_REPEAT))
			block->simple = false;
	return true;
}

/*
 * el71-native: decoded-block cache.  decode_block() depends on the pc, the program context, the decode cache and
 * the repeat / block-repeat state only; a block is reused when all of them match.  Fetch-split blocks and failed
 * decodes are never cached.  Entries are decoded in place (an iblock_t may point into itself).
 */
#define BC_ENTRIES	4096U
typedef struct bc_entry_t {
	uint32_t gen, ctx, pc, end, start;
	uint8_t valid, repeat, lp, bcn;
	iblock_t block;
} bc_entry_t;
static bc_entry_t *bc_entries;

static iblock_t *prepare_block_cached(teak_tcg_core_t *core, iblock_t *scratch) {
	teak_state_t *s = &core->state;
	if (s->fetch_split_pending)
		return prepare_block(core, scratch) ? scratch : NULL;
	if (ic_owner != core->cache_id) {	/* ic_decode would flush: do it first */
		ic_owner = core->cache_id;
		teak_tcg_invalidate_all(core);
	}
	if (bc_entries == NULL)
		bc_entries = g_new0(bc_entry_t, BC_ENTRIES);
	uint8_t slot = teak_block_repeat_slot(s->bcn);
	uint32_t end = s->lp ? s->block_repeat_end[slot] : 0, start = s->lp ? s->block_repeat_start[slot] : 0;
	bc_entry_t *e = &bc_entries[(s->pc ^ (s->pc >> 12)) & (BC_ENTRIES - 1)];
	if (e->valid && e->gen == bc_generation && e->pc == s->pc && e->ctx == core->program_context &&
		e->repeat == s->repeat_active && e->lp == s->lp && e->bcn == s->bcn && e->end == end && e->start == start)
		return &e->block;
	e->valid = 0;
	uint32_t gen = bc_generation;
	if (!prepare_block(core, &e->block))
		return NULL;
	if (gen != bc_generation)	/* decoding itself invalidated something (cache owner change) */
		return &e->block;
	e->gen = gen;
	e->ctx = core->program_context;
	e->pc = s->pc;
	e->repeat = s->repeat_active;
	e->lp = s->lp;
	e->bcn = s->bcn;
	e->end = end;
	e->start = start;
	e->valid = 1;
	return &e->block;
}

uint32_t *teak_trace_ring;
unsigned teak_trace_pos;
uint32_t teak_trace_watch_pc = 0x10000;
#include "teak_jit_arm.h"

static void begin(teak_tcg_core_t *core) {
	core->translation_error_address = core->state.pc;
	core->translation_error = TEAK_TRANSLATION_ERROR_NONE;
	core->last_block_cycles = 0;
	core->advanced_cycles = 0;
	core->synchronization_valid = false;
	core->wait_cycles = 0;
	core->chain_slice_limit = 0;
}

bool teak_tcg_execute_block(teak_tcg_core_t *core) {
	iblock_t scratch, *block;

	begin(core);
	if ((block = prepare_block_cached(core, &scratch)) == NULL)
		return false;
	execute_block(core, block, block_cycles(core, block));
	flush_cycles(core);
	return true;
}

bool teak_tcg_execute_slice(teak_tcg_core_t *core, size_t max_cycles) {
	teak_state_t *s = &core->state;
	iblock_t scratch, *block = NULL;
	bool success = true;

	g_assert(max_cycles != 0);
#ifdef TEAK_JIT
	if (__builtin_expect(teak_jit_mode < 0, 0))
		tj_init_mode();
#endif
	begin(core);
	if (qatomic_read(&s->exit_request) != 0 && qatomic_xchg(&s->exit_request, 0) != 0)	/* el71-native: read first */
		return true;

	for (;;) {
#ifdef TEAK_JIT
		if (teak_jit_mode > 0 && tj_try(core, max_cycles))
			goto ran;
#endif
		if ((block = prepare_block_cached(core, &scratch)) == NULL) {
			if (core->last_block_cycles == 0) {
				success = false;
			} else {
				/* the JIT stops at the uncompiled block and fails on it at the next slice */
				core->translation_error = TEAK_TRANSLATION_ERROR_NONE;
				core->translation_error_address = s->pc;
			}
			break;
		}
		execute_block(core, block, max_cycles - core->last_block_cycles);
#ifdef TEAK_JIT
		if (teak_jit_mode == 1) {	/* el71-native: which blocks stay in the interpreter (EL71_DSP_JIT stats) */
			teak_jit_interp_blocks++;
			teak_jit_interp_pcs[(block->pc ^ block->pc >> 12) & 1023] = block->pc | (uint32_t) block->simple << 20 |
				(uint32_t) tj_block_kind(block) << 24;
			teak_jit_interp_hist[(block->pc ^ block->pc >> 12) & 1023]++;
		}
	ran:
#endif

		/* el71-native debug (EL71_DSP_TRACE=1): ring of recent block start pcs, dumped when the core enters
		 * the mask ROM boot loader wait loop from elsewhere */
		if (__builtin_expect(teak_trace_ring != NULL, 0)) {
			teak_trace_ring[teak_trace_pos++ & 63] = s->pc | (uint32_t) core->program_context << 16;
			static unsigned watch_hits;
			static unsigned watch_follow;
			if (s->pc == teak_trace_watch_pc && watch_hits < 40)
				watch_follow = 6;
			if (watch_follow > 0 && watch_hits++ < 200) {
				watch_follow--;
				fprintf(stderr, "dsp-trace: pc %04x sp %04x page %02x fsplit %u/%04x lastblk %04x n %u ctx %x r %04x %04x %04x %04x %04x %04x a0 %llx a1 %llx", s->pc,
					s->sp, s->page, s->fetch_split_pending, s->fetch_split_target, block ? block->pc : 0xFFFF,
					block ? block->instruction_count : 0, core->program_context, s->r[0], s->r[1], s->r[2], s->r[3], s->r[4], s->r[5],
					(unsigned long long) s->a[0] & 0xFFFFFFFFFULL, (unsigned long long) s->a[1] & 0xFFFFFFFFFULL);
				fprintf(stderr, " lp %u bcn %u rep %u repc %u ie %u |", s->lp, s->bcn, s->repeat_active, s->repc, s->ie);
				if (block != NULL)
					for (uint32_t k = 0; k < block->instruction_count; k++)
						fprintf(stderr, " %04x:%04x/%u", block->instructions[k]->address, block->instructions[k]->word,
							block->instructions[k]->opcode);
				fprintf(stderr, " | simple %u rr %u ebr %u\n", block->simple, block->repeat_resume, block->ends_block_repeat);
			}
			{	/* el71-native debug: a long ring with registers (dumped with the loader entry below) */
				static uint32_t ring2[8192][3];
				static unsigned pos2;
				uint32_t *e2 = ring2[pos2++ & 8191];
				e2[0] = s->pc | (uint32_t) core->program_context << 16;
				e2[1] = teak_jit_mode == 0 && block != NULL ? (uint32_t) (block->pc & 0xFFFF) << 16 | block->instruction_count << 8 | s->fetch_split_pending << 4 | block->splits_delayed_return_slot << 1 | block->fetch_split : 0xFFFFFFFFU;
				e2[2] = (uint32_t) s->sp << 16 | s->page << 8 | (s->r[0] & 0xFF);
				if (s->pc <= 2 && (teak_trace_ring[(teak_trace_pos - 2) & 63] & 0xFFFFU) > 2) {
					uint32_t last = 0xFFFFFFFFU;
					unsigned rep = 0;
					fprintf(stderr, "dsp-trace: long ring (pc ctx | r4 r5 | sp a0l), repeats collapsed:\n");
					for (unsigned k = 0; k < 8192; k++) {
						uint32_t *q = ring2[(pos2 + k) & 8191];
						if (q[0] == last) {
							rep++;
							continue;
						}
						if (rep)
							fprintf(stderr, "dsp-trace:   (x%u)\n", rep);
						rep = 0;
						last = q[0];
						fprintf(stderr, "dsp-trace:   after %05x ctx %04x | block %04x n %u flags %02x | sp %04x page %02x\n", q[0] & 0xFFFF,
							q[0] >> 16, q[1] >> 16, q[1] >> 8 & 0xFF, q[1] & 0xFF, q[2] >> 16, q[2] >> 8 & 0xFF);
					}
				}
			}
			if (s->pc <= 2 || (s->pc >= 0x2000 && s->pc <= 0x20FF)) {
				uint32_t prev = teak_trace_ring[(teak_trace_pos - 2) & 63] & 0xFFFFU;
				if (prev > 2 && (prev < 0x2000 || prev > 0x20FF)) {
					fprintf(stderr, "dsp-trace: entered loader %04x, last blocks:", s->pc);
					for (unsigned k = 0; k < 64; k++)
						fprintf(stderr, " %x", teak_trace_ring[(teak_trace_pos + k) & 63]);
					fprintf(stderr, "\n");
				}
			}
		}
		/* el71-native: plain reads first, the barriers of xchg cost ~100 cycles each on the A53 */
		if (qatomic_read(&s->exit_request) != 0 && qatomic_xchg(&s->exit_request, 0) != 0)
			break;
		bool interrupt_requested = qatomic_read(&s->interrupt_request) != 0 &&
			qatomic_xchg(&s->interrupt_request, 0) != 0;
		if ((interrupt_requested || tcg_pending_interrupts(s) != 0) && teak_tcg_service_interrupt(core))
			core->chain_interrupts++;
		if (core->last_block_cycles >= max_cycles)
			break;
		s->exit_reason = TEAK_EXIT_NONE;
	}
	flush_cycles(core);
	return success;
}
