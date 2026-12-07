#ifndef HW_ARM_PMB887X_DSP_TCG_H
#define HW_ARM_PMB887X_DSP_TCG_H

#include "core.h"

void teak_tcg_request_interrupt(teak_tcg_core_t *core, uint8_t interrupt);
void teak_tcg_set_interrupt(teak_tcg_core_t *core, uint8_t interrupt, bool level);
void teak_tcg_update_irq_lines(teak_tcg_core_t *core, uint8_t lines);
void teak_tcg_request_exit(teak_tcg_core_t *core);
void teak_tcg_set_program_context(teak_tcg_core_t *core, uint32_t context);
bool teak_tcg_service_interrupt(teak_tcg_core_t *core);
size_t teak_tcg_precompile_entry(teak_tcg_core_t *core, uint32_t entry);
void teak_tcg_invalidate_program(teak_tcg_core_t *core, uint32_t address);
void teak_tcg_invalidate_program_range(teak_tcg_core_t *core, uint32_t address, size_t words);
void teak_tcg_invalidate_all(teak_tcg_core_t *core);
bool teak_tcg_execute_block(teak_tcg_core_t *core);
bool teak_tcg_execute_slice(teak_tcg_core_t *core, size_t max_cycles);
/* el71-native block JIT (teak_jit_arm.h): program layout of the context (program_context = generation * banks + bank) */
void teak_jit_set_layout(uint32_t rom_base, uint32_t bank_base, uint32_t bank_count);

#endif
