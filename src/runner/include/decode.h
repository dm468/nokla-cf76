/* decode.h — emulate one faulting ARM/Thumb load/store (ARMv5TE subset that the firmware uses).
 * ARM: LDR/STR/LDRB/STRB (imm, reg, shifted reg; pre/post; writeback; LDRT/STRT treated as plain),
 *      LDRH/STRH/LDRSB/LDRSH/LDRD/STRD, LDM/STM (all modes, writeback, pc in list with interworking), SWP/SWPB.
 * Thumb (16-bit): LDR/STR/LDRB/STRB/LDRH/STRH imm5, register-offset forms incl. LDRSB/LDRSH, LDR literal,
 *      SP-relative, PUSH/POP, LDMIA/STMIA.
 * Every memory access goes through bus_read/bus_write: ITCM shadow, MMIO registry, or plain host memory. */
#pragma once
#include "el71.h"

/* Result codes */
enum { DEC_OK = 0, DEC_UNSUPPORTED = 1, DEC_BUSFAULT = 2 };

/* Emulate the instruction at r->r[15] (state from r->cpsr T bit) and advance pc (or load it).
 * fault_addr: address the kernel reported (for logs). */
int decode_exec_mem(cpu_regs_t *r, uint32_t fault_addr);

/* Single guest-bus accesses (size 1/2/4).  Return false on a wild address (not ITCM/MMIO/mapped). */
bool bus_read(uint32_t addr, unsigned size, uint32_t *val);
bool bus_write(uint32_t addr, unsigned size, uint32_t val);

/* pc of the instruction currently being emulated (for device logs: "who touched this register") */
extern uint32_t bus_cur_pc;
extern uint32_t bus_cur_lr;
/* >0 while an HLE stub performs a firmware routine's MMIO accesses itself (hle_periph.c): no trap counting */
extern int bus_host_access;   /* guest lr at that insn (profile: caller of a hot helper) */

/* Disassembly-lite for logs: "ARM e5801000" / "THUMB 6008" */
const char *decode_insn_str(uint32_t pc, bool thumb, char *buf, size_t n);
