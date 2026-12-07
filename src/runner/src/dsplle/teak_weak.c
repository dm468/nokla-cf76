/* teak_weak.c — weak fallbacks so the runner links before/without the Teak interpreter (teak_interp.c provides
 * the real definitions; the DSP LLE is only started with --dsp=lle). */
#include "dsp_compat.h"
#include "tcg.h"
#define W __attribute__((weak))
W void teak_tcg_request_interrupt(teak_tcg_core_t *c, uint8_t i) {}
W void teak_tcg_set_interrupt(teak_tcg_core_t *c, uint8_t i, bool l) {}
W void teak_tcg_update_irq_lines(teak_tcg_core_t *c, uint8_t l) {}
W void teak_tcg_request_exit(teak_tcg_core_t *c) {}
W void teak_tcg_set_program_context(teak_tcg_core_t *c, uint32_t x) {}
W bool teak_tcg_service_interrupt(teak_tcg_core_t *c) { return false; }
W size_t teak_tcg_precompile_entry(teak_tcg_core_t *c, uint32_t e) { return 0; }
W void teak_tcg_invalidate_program(teak_tcg_core_t *c, uint32_t a) {}
W void teak_tcg_invalidate_program_range(teak_tcg_core_t *c, uint32_t a, size_t w) {}
W void teak_tcg_invalidate_all(teak_tcg_core_t *c) {}
W bool teak_tcg_execute_block(teak_tcg_core_t *c) { dsplle_fatal(__FILE__, __LINE__, "no Teak interpreter linked"); }
W bool teak_tcg_execute_slice(teak_tcg_core_t *c, size_t n) { dsplle_fatal(__FILE__, __LINE__, "no Teak interpreter linked"); }
W void teak_jit_set_layout(uint32_t r, uint32_t b, uint32_t n) {}
