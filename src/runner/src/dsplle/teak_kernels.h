/* teak_kernels.h — native C kernels for the hottest Teak loops of the EL71 mask ROM (el71-native --dsp=lle).
 * Included by teak_jit_arm.h (inside its TEAK_JIT section); GPL-2.0-or-later like the rest of src/dsplle/.
 *
 * The idea is the one of pmb887x-emu's tcg-fast.c.inc (P1, the GSM correlator kernels): a hot loop body is a
 * constant table of decoded instructions that must match program memory exactly; a C runner executes the table
 * fully unrolled with the interpreter's own arithmetic helpers on a LOCAL copy of the Teak state, so the compiler
 * keeps registers/accumulators/flags in host registers and drops dead flag computations, instead of the JIT's
 * load/store per instruction.
 *
 * Integration: a kernel replaces the code of one JIT cache entry (a "simple" block: straight line ending in the
 * loop's back branch).  tj_build() compares the block's decoded instructions with the kernel tables (any address:
 * a table also matches the same code elsewhere, delta = new - table address) and, on a match, installs the
 * kernel's entry as e->code (not chainable into).  One call runs the block once and then, like the JIT's chained
 * self loop, keeps iterating while the branch goes back to the head, doing the chain tail's bookkeeping between
 * iterations (cycle count, exit/interrupt requests, a serviceable interrupt, the slice budget).  Diff mode
 * (EL71_DSP_JIT=diff) runs exactly one iteration, so every kernel iteration is compared with the interpreter.
 *
 * Memory: data accesses go through the page tables.  Before each iteration the addresses it will use are computed
 * (register copy only: table addresses never depend on data) and checked against the page tables; an unmapped
 * page (MMIO) is not modelled: the block runs in the interpreter instead (rc 1), or, after at least one finished
 * iteration, the kernel returns to the slice loop (rc 2) which comes back to the same block.  RAM-only iterations cannot change the request flags (no
 * peripheral runs inside), so checking them between iterations is exact.
 */

#define TK_INLINE static inline __attribute__((always_inline))
#if defined(__clang__)
#define TK_UNROLL _Pragma("clang loop unroll(full)")
#else
#define TK_UNROLL _Pragma("GCC unroll 64")
#endif

typedef struct tk_mem_t {
	const teak_tcg_core_t *core;
	bool bad;
} tk_mem_t;

TK_INLINE uint16_t tk_read(tk_mem_t *m, uint32_t address, teak_data_space_t space) {
	const uint16_t *page;
	address &= 0xFFFFU;
	page = m->core->data_map.read_pages[space][address >> TEAK_DATA_PAGE_SHIFT];
	if (__builtin_expect(page == NULL, 0)) {
		m->bad = true;
		return 0;
	}
	return page[address & (TEAK_DATA_PAGE_WORDS - 1)];
}

TK_INLINE void tk_write(tk_mem_t *m, uint32_t address, uint16_t value) {
	uint16_t *page, *p;
	address &= 0xFFFFU;
	page = m->core->data_map.write_pages[address >> TEAK_DATA_PAGE_SHIFT];
	if (__builtin_expect(page == NULL, 0)) {
		m->bad = true;
		return;
	}
	p = &page[address & (TEAK_DATA_PAGE_WORDS - 1)];
	if (__builtin_expect(tj_phase != TJ_PHASE_OFF, 0))	/* diff mode: the same log entry as dwrite() */
		tj_log_add(TJ_LOG_RAMW, address, value, *p);
	*p = value;
}

/* tcg_mov_read_register / tcg_mov_write_register for r0..r7/y0 and the accumulator halves (others: *ok = false) */
TK_INLINE uint16_t tk_mov_read(teak_state_t *s, uint8_t reg, bool *ok) {
	if (reg <= 7)
		return *rn_old(s, reg);
	if ((reg >= 16 && reg <= 19) || (reg >= 26 && reg <= 29)) {
		uint64_t accumulator = reg <= 19 ? s->b[reg & 1U] : s->a[reg & 1U];
		bool high = reg <= 19 ? reg < 18 : reg >= 28;
		accumulator = tcg_data_bus_saturate(s, accumulator);
		return high ? accumulator >> 16 : accumulator;
	}
	if (reg == 24 || reg == 25)
		return (uint16_t) s->a[reg & 1U];
	*ok = false;
	return 0;
}

TK_INLINE void tk_mov_write(teak_state_t *s, uint8_t reg, uint16_t value, bool *ok) {
	if (reg <= 7) {
		*rn_old(s, reg) = value;
		return;
	}
	if ((reg >= 16 && reg <= 19) || (reg >= 26 && reg <= 29)) {
		uint64_t *accumulator = reg <= 19 ? &s->b[reg & 1U] : &s->a[reg & 1U];
		bool high = reg <= 19 ? reg < 18 : reg >= 28;
		if (high)
			*accumulator = (uint64_t) (int64_t) (int32_t) ((uint32_t) value << 16);
		else
			*accumulator = value;
		flags64(s, *accumulator);
		return;
	}
	*ok = false;
}

/* exec_insn() for the opcodes the kernels use, memory through tk_read/tk_write; same helpers, same order.
 * Returns false for an opcode it does not model (the kernel tables only hold modelled ones: checked at init). */
TK_INLINE bool tk_exec0(teak_state_t *s, tk_mem_t *m, const teak_insn_t *in, uint32_t delta) {
	uint16_t next_pc = (uint16_t) (insn_end(in) + delta);

	switch (in->opcode) {
		case TEAK_OP_NOP:
			return true;
		case TEAK_OP_SHIFT_IMMEDIATE: {
			uint64_t value = *ab(s, in->source_accumulator) & TEAK_ACCUMULATOR_MASK;
			uint64_t result;
			if (in->shift > 0)
				result = shift_left(s, value, in->shift);
			else if (in->shift < 0)
				result = shift_right(s, value, -in->shift);
			else
				result = shift_zero(s, value);
			result = (uint64_t) sx36(result & TEAK_ACCUMULATOR_MASK);
			flags64(s, result);
			*ab(s, in->destination_accumulator) = result;
			return true;
		}
		case TEAK_OP_MULTIPLY_DUAL_RN: {
			uint16_t ya = rn_address(s, in->y_address_register, in->y_step, false);
			uint16_t xa = rn_address(s, in->address_register, in->step, false);
			uint16_t yv = tk_read(m, ya, TEAK_DATA_SPACE_Y);
			uint16_t xv = tk_read(m, xa, TEAK_DATA_SPACE_XZ);
			s->y[0] = yv;
			multiply_operation(s, in, in->multiply_operation, xv);
			return true;
		}
		case TEAK_OP_MULTIPLY_RN_STEP: {
			uint16_t a = rn_address(s, in->address_register, in->step, in->disable_modulo);
			multiply_operation(s, in, in->multiply_operation, tk_read(m, a, TEAK_DATA_SPACE_ALL));
			return true;
		}
		case TEAK_OP_MULTIPLY_REGISTER:
			if (in->register_code > 7)
				return false;
			multiply_operation(s, in, in->multiply_operation, *rn_old(s, in->register_code));
			return true;
		case TEAK_OP_MODIFY_RN:
			rn_address(s, in->address_register, in->step, in->disable_modulo);
			s->fr = s->r[in->address_register] == 0;
			return true;
		case TEAK_OP_MODA4_ACCUMULATOR:
		case TEAK_OP_MODB3_ACCUMULATOR: {
			if (!cond_true(s, in->condition))
				return true;
			uint64_t *accumulator = in->opcode == TEAK_OP_MODB3_ACCUMULATOR ? &s->b[in->accumulator_index] :
				&s->a[in->accumulator_index];
			uint64_t value = *accumulator & TEAK_ACCUMULATOR_MASK;
			uint64_t result;
			switch (in->moda_operation) {
				case TEAK_MODA_CLR:
					result = 0;
					break;
				case TEAK_MODA_CLRR:
					result = 0x8000;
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
				case TEAK_MODA_COPY:
					result = s->a[in->accumulator_index ^ 1U];
					break;
				default:
					return false;
			}
			result = (uint64_t) sx36(result & TEAK_ACCUMULATOR_MASK);
			flags64(s, result);
			*accumulator = result;
			return true;
		}
		case TEAK_OP_ALU_REGISTER_ACCUMULATOR: {
			teak_alu_operation_t op = in->alu_operation;
			uint8_t reg = in->register_code;
			if (op != TEAK_ALU_ADD && op != TEAK_ALU_SUB)
				return false;
			if (reg == 11) {
				alu_accumulator(s, in->accumulator_index, op, shifted_product(s));
				return true;
			}
			if (reg == 24 || reg == 25) {
				alu_accumulator(s, in->accumulator_index, op, s->a[reg - 24] & TEAK_ACCUMULATOR_MASK);
				return true;
			}
			return false;
		}
		case TEAK_OP_MOV_REGISTER_REGISTER: {
			uint8_t source = in->register_code, destination = in->destination_register_code;
			bool a_destination = destination >= 24 && destination <= 29;
			if (source == 11 && a_destination) {
				uint64_t product = shifted_product(s);
				flags64(s, product);
				*acc_reg(s, destination) = product;
				return true;
			}
			if ((source == 24 || source == 25) && (a_destination || (destination >= 16 && destination <= 19)))
				return false;
			if (source == 11 || destination == 12)
				return false;
			bool ok = true;
			uint16_t v = tk_mov_read(s, source, &ok);
			tk_mov_write(s, destination, v, &ok);
			return ok;
		}
		case TEAK_OP_MOV_DATA_RN_STEP_REGISTER: {
			uint8_t reg = in->register_code;
			uint16_t value = tk_read(m, rn_address(s, in->address_register, in->step, in->disable_modulo),
				TEAK_DATA_SPACE_ALL);
			uint64_t accumulator;
			if (reg <= 7) {
				*rn_old(s, reg) = value;
				return true;
			}
			if (!is_acc_reg(reg))
				return false;
			if (reg >= 24 && reg <= 25)
				accumulator = ext16s(value);
			else if (reg <= 17 || reg >= 28)
				accumulator = (uint64_t) (int64_t) (int32_t) ((uint32_t) value << 16);
			else
				accumulator = value;
			flags64(s, accumulator);
			*acc_reg(s, reg) = accumulator;
			return true;
		}
		case TEAK_OP_MOV_REGISTER_DATA_RN_STEP: {
			uint8_t reg = in->register_code;
			bool full_accumulator = reg == 24 || reg == 25;
			bool accumulator_half = is_acc_reg(reg) && !full_accumulator;
			uint16_t value;
			if (reg <= 7) {
				value = *rn_old(s, reg);
			} else if (accumulator_half) {
				uint64_t accumulator = *acc_reg(s, reg);
				bool high = reg <= 17 || reg >= 28;
				saturate(s, &accumulator, s->sat);
				if (high)
					accumulator >>= 16;
				value = (uint16_t) accumulator;
			} else {
				return false;
			}
			tk_write(m, rn_address(s, in->address_register, in->step, in->disable_modulo), value);
			return true;
		}
		case TEAK_OP_BRANCH_RELATIVE:
		case TEAK_OP_BRANCH_ABSOLUTE:
			if (cond_true(s, in->condition)) {
				s->pc = (uint16_t) (in->branch_target + delta);
				s->exit_reason = TEAK_EXIT_BRANCH;
			} else {
				s->pc = next_pc;
				s->exit_reason = TEAK_EXIT_NONE;
			}
			return true;
		default:
			return false;
	}
}

TK_INLINE bool tk_exec(teak_state_t *s, tk_mem_t *m, const teak_insn_t *in, uint32_t delta) {
	bool ok = tk_exec0(s, m, in, delta);
	if (in->opcode != TEAK_OP_BRANCH_RELATIVE && in->opcode != TEAK_OP_BRANCH_ABSOLUTE)
		s->pc = (uint16_t) (insn_end(in) + delta);
	return ok;
}

/* ---------------------------------------------------------------------------------------------- kernel tables */
typedef struct tk_kernel_t tk_kernel_t;
struct tk_kernel_t {
	const char *name;
	const teak_insn_t *insns;
	uint32_t count;
	const uint8_t *segs;	/* instructions per interpreter block of the loop body; segs[0] = the replaced block */
	uint32_t nsegs;
	int (*run)(teak_tcg_core_t *core, tk_kernel_t *k, uint32_t delta);
	uint64_t runs, iterations, bails;
};

/* rn_address() on a register copy: the address the instruction uses, r[] stepped (for the page pre-check) */
TK_INLINE uint16_t tk_rn(uint16_t *r, const teak_state_t *s, uint8_t ar, teak_step_t step_mode, bool disable_modulo) {
	uint16_t address = r[ar];
	int32_t step;
	uint32_t updated;

	if (step_mode == TEAK_STEP_ZERO)
		return address;
	if (step_mode == TEAK_STEP_INCREASE)
		step = 1;
	else if (step_mode == TEAK_STEP_DECREASE)
		step = -1;
	else
		step = sextract32(ar < 4 ? s->stepi : s->stepj, 0, 7);
	if (!disable_modulo && ar < TEAK_MODULO_REGISTERS) {
		const teak_modulo_step_t *mo = &s->modulo_steps[ar][step_mode - TEAK_STEP_INCREASE];
		uint32_t low = address & mo->mask;
		updated = (low + (uint32_t) step) & mo->mask;
		if (low == mo->boundary)
			updated = mo->wrap_target;
		updated |= address & ~mo->mask;
	} else {
		updated = address + (uint32_t) step;
	}
	r[ar] = (uint16_t) updated;
	return address;
}

TK_INLINE bool tk_page(const teak_tcg_core_t *core, uint16_t address, int space) {	/* space 3: write */
	if (space == 3)
		return core->data_map.write_pages[address >> TEAK_DATA_PAGE_SHIFT] != NULL;
	return core->data_map.read_pages[space][address >> TEAK_DATA_PAGE_SHIFT] != NULL;
}

/* every data access of one iteration from state s hits a mapped page (tables only hold instructions whose
 * addresses do not depend on data: checked by tk_init) */
TK_INLINE bool tk_check(const teak_state_t *s, const teak_tcg_core_t *core, const teak_insn_t *insns, uint32_t count) {
	uint16_t r[8];
	bool ok = true;

	memcpy(r, s->r, sizeof(r));
	TK_UNROLL
	for (uint32_t i = 0; i < count; i++) {
		const teak_insn_t *in = &insns[i];
		switch (in->opcode) {
			case TEAK_OP_MULTIPLY_DUAL_RN: {
				uint16_t ya = tk_rn(r, s, in->y_address_register, in->y_step, false);
				uint16_t xa = tk_rn(r, s, in->address_register, in->step, false);
				ok &= tk_page(core, ya, TEAK_DATA_SPACE_Y) & tk_page(core, xa, TEAK_DATA_SPACE_XZ);
				break;
			}
			case TEAK_OP_MULTIPLY_RN_STEP:
			case TEAK_OP_MOV_DATA_RN_STEP_REGISTER:
				ok &= tk_page(core, tk_rn(r, s, in->address_register, in->step, in->disable_modulo),
					TEAK_DATA_SPACE_ALL);
				break;
			case TEAK_OP_MOV_REGISTER_DATA_RN_STEP:
				ok &= tk_page(core, tk_rn(r, s, in->address_register, in->step, in->disable_modulo), 3);
				break;
			case TEAK_OP_MODIFY_RN:
				tk_rn(r, s, in->address_register, in->step, in->disable_modulo);
				break;
			case TEAK_OP_MOV_REGISTER_REGISTER:
				if (in->register_code <= 7 && in->destination_register_code <= 7) {
					uint8_t d = in->destination_register_code, src = in->register_code;
					uint16_t v = src < 6 ? r[src] : src == 6 ? r[7] : s->y[0];
					if (d < 6)
						r[d] = v;
					else if (d == 6)
						r[7] = v;
				}
				break;
			default:
				break;
		}
	}
	return ok;
}

/* the state fields a kernel reads (copied in) and may change (copied in and out): no whole-struct copies, so the
 * compiler keeps them in registers */
#define TK_RW_FIELDS(X) X(a) X(b) X(p) X(product_extension) X(r) X(x) X(y) X(fz) X(fm) X(fn) X(fv) X(fe) X(fc0) \
	X(flm) X(fvl) X(fr) X(pc) X(exit_reason)
#define TK_RO_FIELDS(X) X(product_shift) X(sat) X(sata) X(s) X(stepi) X(stepj) X(modulo_steps) X(ie) X(interrupt_mask)
#define TK_COPY_IN(f) memcpy(&st->f, &core->state.f, sizeof(st->f));
#define TK_COPY_OUT(f) memcpy(&core->state.f, &st->f, sizeof(st->f));

TK_INLINE void tk_load(teak_state_t *st, const teak_tcg_core_t *core) {
	TK_RW_FIELDS(TK_COPY_IN)
	TK_RO_FIELDS(TK_COPY_IN)
}

TK_INLINE void tk_commit(teak_tcg_core_t *core, teak_state_t *st) {
	TK_RW_FIELDS(TK_COPY_OUT)
}

static bool tk_broken;	/* a pre-checked iteration hit an unmapped page: kernel bug, kernels off */

/* the chain tail's checks after a block (tj_emit_chain_tail): exit/interrupt request, a serviceable interrupt, the
 * slice budget; true: stop (the slice loop takes over) */
TK_INLINE bool tk_stop(teak_tcg_core_t *core, const teak_state_t *st) {
	uint32_t er = qatomic_read(&core->state.exit_request), ir = qatomic_read(&core->state.interrupt_request);
	uint32_t pi = qatomic_read(&core->state.pending_interrupts), il = qatomic_read(&core->state.interrupt_lines);
	if ((er | ir) != 0)
		return true;
	if ((pi | il) != 0) {
		uint32_t pend = pi | il;
		if (pend & 8)
			return true;
		if (st->ie && (pend & st->interrupt_mask & 7))
			return true;
	}
	return core->last_block_cycles >= core->chain_cycle_limit;
}

/* runs the loop body (segments = the interpreter's blocks, the first one is the block the kernel replaces) on a
 * local copy of the state.  Returns with the core in the state after a block whose epilogue the caller does (rc
 * 0: the loop was left, or diff mode), after the chain-tail epilogue of the last block run (rc 2), or untouched
 * (rc 1: the interpreter runs the block) */
TK_INLINE int tk_run(teak_tcg_core_t *core, const teak_insn_t *insns, uint32_t count, const uint8_t *segs,
	uint32_t nsegs, tk_kernel_t *k, uint32_t delta
) {
	teak_state_t st;
	tk_mem_t m;
	uint32_t head = (uint16_t) (insns[0].address + delta);
	bool loop = tj_chain_on && teak_jit_mode == 1;
	uint64_t iterations = 0;

	tk_load(&st, core);
	m.core = core;
	m.bad = false;
	k->runs++;
	for (;;) {
		if (__builtin_expect(!tk_check(&st, core, insns, count), 0)) {
			k->bails++;
			k->iterations += iterations;
			if (iterations == 0)
				return 1;
			tk_commit(core, &st);
			return 2;
		}
		uint32_t i0 = 0;
		TK_UNROLL
		for (uint32_t sg = 0; sg < nsegs; sg++) {
			uint32_t n = segs[sg];
			if (sg > 0) {
				/* block boundary inside the loop body */
				if (st.pc != (uint16_t) (insns[i0].address + delta)) {	/* the previous block left the loop */
					k->iterations += iterations;
					tk_commit(core, &st);
					return 0;
				}
				core->last_block_cycles += core->batch_block_cycles + core->wait_cycles;
				core->wait_cycles = 0;
				if (!loop || tk_stop(core, &st)) {
					k->iterations += iterations;
					tk_commit(core, &st);
					return 2;
				}
				st.exit_reason = TEAK_EXIT_NONE;
				core->batch_block_cycles = n;
			}
			TK_UNROLL
			for (uint32_t i = 0; i < n; i++)
				(void) tk_exec(&st, &m, &insns[i0 + i], delta);
			i0 += n;
			if (!loop && sg == 0)
				break;
		}
		if (__builtin_expect(m.bad, 0)) {
			fprintf(stderr, "dsp-kernel: %s: unmapped access after the pre-check: kernels off\n", k->name);
			tk_broken = true;
		}
		iterations++;
		if (!loop) {	/* diff mode: the first block only */
			k->iterations += iterations;
			tk_commit(core, &st);
			return 0;
		}
		if (st.pc != head) {	/* leaves the loop: tj_exec does block_epilogue */
			k->iterations += iterations;
			tk_commit(core, &st);
			return 0;
		}
		core->last_block_cycles += core->batch_block_cycles + core->wait_cycles;
		core->wait_cycles = 0;
		if (tk_stop(core, &st)) {
			k->iterations += iterations;
			tk_commit(core, &st);
			return 2;
		}
		st.exit_reason = TEAK_EXIT_NONE;
		core->batch_block_cycles = segs[0];
	}
}

#define TK_KERNEL(name, ...) \
	static const uint8_t tk_segs_##name[] = { __VA_ARGS__ }; \
	static int tk_run_##name(teak_tcg_core_t *core, tk_kernel_t *k, uint32_t delta) { \
		return tk_run(core, tk_tab_##name, ARRAY_SIZE(tk_tab_##name), tk_segs_##name, ARRAY_SIZE(tk_segs_##name), k, \
			delta); \
	}
#define TK_ENTRY(name) { #name, tk_tab_##name, ARRAY_SIZE(tk_tab_##name), tk_segs_##name, ARRAY_SIZE(tk_segs_##name), \
	tk_run_##name, 0, 0, 0 }
#include "teak_kernels_tab.h"

/* ---------------------------------------------------------------------------------------------- matching */
static bool tk_same_insn(const teak_insn_t *a, const teak_insn_t *b, uint32_t delta) {
	teak_insn_t x = *b;
	x.address = (x.address + delta) & 0xFFFFU;
	if (x.branch_target != 0)
		x.branch_target = (x.branch_target + delta) & 0xFFFFU;
	return a->opcode == x.opcode && a->address == x.address && a->word == x.word && a->words == x.words &&
		(a->words < 2 || a->expansion == x.expansion) && a->branch_target == x.branch_target &&
		a->register_code == x.register_code && a->destination_register_code == x.destination_register_code &&
		a->address_register == x.address_register && a->y_address_register == x.y_address_register &&
		a->accumulator_index == x.accumulator_index && a->source_accumulator == x.source_accumulator &&
		a->destination_accumulator == x.destination_accumulator && a->alu_operation == x.alu_operation &&
		a->moda_operation == x.moda_operation && a->multiply_operation == x.multiply_operation &&
		a->condition == x.condition && a->step == x.step && a->y_step == x.y_step && a->shift == x.shift &&
		a->disable_modulo == x.disable_modulo;
}

static bool tk_enabled;	/* EL71_DSP_KERNELS=1 turns them on (measured slower than the JIT on the A53: off by default) */
static bool tk_checked;

static void tk_init(void) {
	if (tk_checked)
		return;
	tk_checked = true;
	const char *v = getenv("EL71_DSP_KERNELS");
	tk_enabled = v != NULL && atoi(v) != 0;
	/* every table instruction must be modelled by tk_exec */
	for (unsigned k = 0; k < ARRAY_SIZE(tk_kernels); k++) {
		for (uint32_t i = 0; i < tk_kernels[k].count; i++) {
			teak_state_t s;
			tk_mem_t m = { .core = NULL, .bad = true };
			memset(&s, 0, sizeof(s));
			const teak_insn_t *in = &tk_kernels[k].insns[i];
			if (in->opcode == TEAK_OP_MOV_DATA_RN_STEP_REGISTER && in->register_code <= 6) {
				fprintf(stderr, "dsp-kernel: %s insn %u loads an address register: kernel off\n", tk_kernels[k].name, i);
				tk_kernels[k].count = 0;
			}
			if (in->opcode == TEAK_OP_MOV_REGISTER_REGISTER && in->register_code > 7 &&
				(in->destination_register_code <= 6)) {
				fprintf(stderr, "dsp-kernel: %s insn %u sets an address register from data: kernel off\n",
					tk_kernels[k].name, i);
				tk_kernels[k].count = 0;
			}
			bool mem = in->opcode == TEAK_OP_MULTIPLY_DUAL_RN || in->opcode == TEAK_OP_MULTIPLY_RN_STEP ||
				in->opcode == TEAK_OP_MOV_DATA_RN_STEP_REGISTER || in->opcode == TEAK_OP_MOV_REGISTER_DATA_RN_STEP;
			for (int j = 0; j < TEAK_MODULO_REGISTERS; j++)
				for (int q = 0; q < TEAK_MODULO_STEP_MODES; q++)
					s.modulo_steps[j][q].mask = 0xFFFF;
			if (!mem && !tk_exec(&s, &m, in, 0)) {
				fprintf(stderr, "dsp-kernel: %s insn %u (op %u) not modelled: kernel off\n", tk_kernels[k].name, i,
					in->opcode);
				tk_kernels[k].count = 0;
			}
		}
	}
}

/* the kernel for a translated block, or NULL; *delta = block address - table address */
static tk_kernel_t *tk_match(teak_tcg_core_t *core, const iblock_t *b, uint32_t *delta) {
	tk_init();
	if (!tk_enabled || tk_broken || b->repeat_resume || b->ends_block_repeat || !b->simple)
		return NULL;
	for (unsigned k = 0; k < ARRAY_SIZE(tk_kernels); k++) {
		tk_kernel_t *kk = &tk_kernels[k];
		if (kk->count == 0 || kk->segs[0] != b->instruction_count)
			continue;
		uint32_t d = (b->instructions[0]->address - kk->insns[0].address) & 0xFFFFU;
		uint32_t i;
		for (i = 0; i < kk->segs[0]; i++)
			if (!tk_same_insn(b->instructions[i], &kk->insns[i], d))
				break;
		bool ok = i == kk->segs[0];
		for (; ok && i < kk->count; i++) {	/* the rest of the loop body, decoded from memory */
			teak_insn_t in;
			memset(&in, 0, sizeof(in));
			ok = teak_decode(core, (kk->insns[i].address + d) & 0xFFFFU, &in) && tk_same_insn(&in, &kk->insns[i], d);
		}
		if (ok) {
			*delta = d;
			return kk;
		}
	}
	return NULL;
}

void teak_kernels_report(void (*out)(const char *line)) {
	char line[200];
	for (unsigned k = 0; k < ARRAY_SIZE(tk_kernels); k++) {
		snprintf(line, sizeof line, "kernel %-10s runs %llu iterations %llu bails %llu", tk_kernels[k].name,
			(unsigned long long) tk_kernels[k].runs, (unsigned long long) tk_kernels[k].iterations,
			(unsigned long long) tk_kernels[k].bails);
		out(line);
	}
}

/* ---------------------------------------------------------------------------------------------- table dumper
 * teak_kernel_dump(key, n): prints n decoded mask ROM instructions from key (bank << 16 | address) as teak_insn_t
 * initializers (used to write teak_kernels_tab.h; tests/test_dsp_jit.c with EL71_KDUMP=key,n) */
void teak_kernel_dump(uint32_t key, unsigned n) {
	static teak_tcg_core_t core0;
	teak_tcg_core_t *core = &core0;
	uint32_t bank = key >> 16, a = key & 0xFFFFU;

	st_prog = calloc(0x10000, 2);
	st_dat = calloc(0x10000, 2);
	teak_memory_t mm = { .program = { NULL, st_pr, st_pw, NULL }, .data = { NULL, st_dr, st_dw, NULL } };
	teak_tcg_init(core, &mm);
	for (uint32_t k = 0; k < 0x8000; k++)
		st_prog[0x2000 + k] = (uint16_t) (dsplle_prom_0801[2 * k] | dsplle_prom_0801[2 * k + 1] << 8);
	for (uint32_t k = 0; k < 0x6000; k++) {
		uint32_t w = 0x8000 + bank * 0x6000 + k;
		st_prog[0xA000 + k] = (uint16_t) (dsplle_prom_0801[2 * w] | dsplle_prom_0801[2 * w + 1] << 8);
	}
	for (unsigned i = 0; i < n; i++) {
		teak_insn_t in;
		memset(&in, 0, sizeof(in));
		if (!teak_decode(core, a, &in)) {
			printf("/* %04x: decode failed */\n", a);
			break;
		}
		printf("\t{ .opcode = %u, .address = 0x%04X, .word = 0x%04X, .words = %u", in.opcode, in.address, in.word,
			in.words);
#define TKD(f) if (in.f) printf(", ." #f " = %d", (int) in.f)
		if (in.words > 1)
			printf(", .expansion = 0x%04X", in.expansion);
		if (in.branch_target)
			printf(", .branch_target = 0x%04X", in.branch_target);
		TKD(immediate); TKD(memory_offset); TKD(register_code); TKD(destination_register_code); TKD(address_register);
		TKD(y_address_register); TKD(accumulator_index); TKD(source_accumulator); TKD(destination_accumulator);
		TKD(memory_address); TKD(bit_index); TKD(accumulator_test); TKD(alu_operation); TKD(moda_operation);
		TKD(exponent_source); TKD(minmax_operation); TKD(write_accumulator); TKD(memory_source); TKD(alb_operation);
		TKD(multiply_operation); TKD(condition); TKD(step); TKD(y_step); TKD(swap_operation); TKD(special_register);
		TKD(shift); TKD(disable_modulo); TKD(context_switch);
		if (in.alu_operand)
			printf(", .alu_operand = 0x%llxULL", (unsigned long long) in.alu_operand);
#undef TKD
		printf(" },\n");
		a += in.words;
	}
	fflush(stdout);
	free(st_prog);
	free(st_dat);
}

static int tk_call(teak_tcg_core_t *core, tk_kernel_t *k, uint32_t delta) {
	return k->run(core, k, delta);
}

/* ---------------------------------------------------------------------------------------------- benchmark
 * teak_kernel_bench(): host ns per Teak cycle of "call SUB; br" loops over the mask ROM subroutines that hold the
 * kernel loops, kernels on and off (JIT + chaining both times).  tests/test_dsp_jit.c with EL71_KBENCH=1. */
#include <time.h>
static uint64_t tk_now(void) {
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t) t.tv_sec * 1000000000ull + (uint64_t) t.tv_nsec;
}

void teak_kernel_bench(void) {
	static teak_tcg_core_t core0;
	teak_tcg_core_t *core = &core0;
	static const struct { uint16_t sub; uint16_t count; const char *what; } subs[] = {
		{ 0xE3DF, 160, "gain_e3e2 (E3DF)" }, { 0xE268, 80, "biq2_e26c (E268)" }, { 0xDDFF, 160, "mac_de09 (DDFF)" },
		{ 0xE495, 80, "aac_e4a5 (E495)" },
	};

	if (getenv("EL71_DSP_JIT_MAP") && tj_map_file == NULL) {	/* code dump of the bench translations */
		char path[512];
		snprintf(path, sizeof path, "%s.map", getenv("EL71_DSP_JIT_MAP"));
		tj_map_file = fopen(path, "w");
		snprintf(path, sizeof path, "%s.code", getenv("EL71_DSP_JIT_MAP"));
		tj_code_file = fopen(path, "wb");
		if (tj_map_file == NULL || tj_code_file == NULL)
			tj_map_file = NULL;
	}
	st_prog = calloc(0x10000, 2);
	st_dat = calloc(0x10000, 2);
	if (!tj_code_init())
		return;
	if (tj_links == NULL)
		tj_links = calloc(TJ_MAX_LINKS, sizeof(tj_link_t));
	teak_memory_t mm = { .program = { NULL, st_pr, st_pw, NULL }, .data = { NULL, st_dr, st_dw, NULL },
		.y_space_base = 0xEC00, .advance_cycles = st_ac, .cycle_sensitive_base = 0xDE00, .cycle_sensitive_size = 0x100 };
	teak_tcg_init(core, &mm);
	teak_data_map_read(core, 0, 0xDE00, st_dat);
	teak_data_map_write(core, 0, 0xDE00, st_dat);
	teak_data_map_read(core, 0xDF00, 0x2100, st_dat + 0xDF00);
	teak_data_map_write(core, 0xDF00, 0x2100, st_dat + 0xDF00);
	for (uint32_t k = 0; k < 0x8000; k++)
		st_prog[0x2000 + k] = (uint16_t) (dsplle_prom_0801[2 * k] | dsplle_prom_0801[2 * k + 1] << 8);
	for (uint32_t k = 0; k < 0x6000; k++) {
		uint32_t w = 0x8000 + 1 * 0x6000 + k;
		st_prog[0xA000 + k] = (uint16_t) (dsplle_prom_0801[2 * w] | dsplle_prom_0801[2 * w + 1] << 8);
	}
	tk_init();
	for (unsigned si = 0; si < ARRAY_SIZE(subs); si++) {
		for (int on = 0; on < 2; on++) {
			for (unsigned k = 0; k < 0x10000; k++)
				st_dat[k] = (uint16_t) (k * 2654435761u >> 20);
			st_prog[0x100] = 0x41C0;
			st_prog[0x101] = subs[si].sub;
			st_prog[0x102] = 0x4180;
			st_prog[0x103] = 0x0100;
			teak_tcg_reset(core, 0x100);
			teak_tcg_invalidate_all(core);
			tj_flush();
			memset(&core->state, 0, offsetof(teak_state_t, fz));
			teak_state_t *s = &core->state;
			s->pc = 0x100;
			s->sp = 0x0900;
			for (int r = 0; r < 6; r++)
				s->r[r] = (uint16_t) (0x0400 + 0x100 * r);
			s->stepi = 1;
			s->stepj = 0x7F;
			s->modulo_enable = 0;
			s->a[1] = subs[si].count;
			s->product_shift = 0;
			teak_update_modulo_steps(s);
			teak_jit_mode = 1;
			tj_chain_on = true;
			tk_enabled = on;
			uint64_t cycles = 0, t0 = 0;
			for (unsigned rep = 0; rep < 2000; rep++) {
				if (rep == 200) {
					t0 = tk_now();
					cycles = 0;
				}
				for (int r = 0; r < 6; r++)	/* the subroutines walk their buffers: restart them */
					s->r[r] = (uint16_t) (0x0400 + 0x100 * r);
				s->r[4] = 0xEC40;	/* coefficients: Y space */
				s->a[1] = subs[si].count;
				s->exit_reason = TEAK_EXIT_NONE;
				core->last_block_cycles = 0;
				core->advanced_cycles = 0;
				teak_tcg_execute_slice(core, (size_t) subs[si].count * 80);
				cycles += core->last_block_cycles;
			}
			uint64_t ns = tk_now() - t0;
			printf("bench %-18s kernels %s: %.2f ns per Teak cycle (%.1f M cycles/s)\n", subs[si].what, on ? "on " : "off",
				(double) ns / (double) cycles, (double) cycles * 1e3 / (double) ns);
		}
	}
	tk_enabled = true;
	tj_chain_on = false;
	for (unsigned k = 0; k < ARRAY_SIZE(tk_kernels); k++)
		printf("  %s: runs %llu iterations %llu bails %llu\n", tk_kernels[k].name, (unsigned long long) tk_kernels[k].runs,
			(unsigned long long) tk_kernels[k].iterations, (unsigned long long) tk_kernels[k].bails);
	fflush(stdout);
}
