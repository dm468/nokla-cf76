/* exthp.h — optional extra heap for ELFs (and the Java heap) beyond the original 16 MB SDRAM (dev/exthp.c).
 * EL71_EXTHEAP_MB=N (default 0 = off, max 87): anonymous RWX memory in two windows that look like SDRAM/heap to the
 * firmware: A9100000-ABFFFFFF (47 MB, between the A9000000 pages and the VM window) then AD800000-AFFFFFFF (40 MB,
 * right after the VM window).  NOT A4000000: with the Java heap there the main menu no longer opened (the firmware
 * apparently treats A0-A7 pointers as flash/ROM).  ELF library calls (swilib malloc 0x14, mfree 0x15, calloc 0x92,
 * realloc 0xBA, GetFreeRamAvail 0x5F, malloc_adr/mfree_adr) from RAM code are served from it on the host; firmware
 * code in flash keeps the firmware heap.  A firmware mfree() of an ext pointer (GUI or message an ELF malloc'ed and
 * the firmware frees) is caught at its "MemSysFreeInvalMemPtr" svc 2 (A0092DA0) and freed here. */
#pragma once
#include "el71.h"
#include "trap.h"

#define EXTHP_NAR 2
extern uint32_t exthp_size;                       /* total mapped, 0 = off */
extern uint32_t exthp_lo[EXTHP_NAR], exthp_sz[EXTHP_NAR];
static inline bool exthp_owns(uint32_t p) { return p - exthp_lo[0] < exthp_sz[0] || p - exthp_lo[1] < exthp_sz[1]; }

/* swi.c: serve swilib number `num` (r0..r3 = args); true -> r0/pc already set (pc = ret, Thumb per `thumb`) */
bool exthp_swi(cpu_regs_t *r, uint32_t num, uint32_t ret, bool thumb);
/* free bytes of the ext heap (0 when off): what an ELF's GetFreeRamAvail returns; rsvc OVL_INFO (thread F) */
uint32_t exthp_free(void);
/* swi.c: svc 2 site inside the firmware free (A0092DA0) with r4 = ptr-12 -> free it and return from A0092D84 */
bool exthp_fw_free_sexit(cpu_regs_t *r, uint32_t site);
