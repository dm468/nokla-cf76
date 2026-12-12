/* exthp.h — extra heap for ELFs (and the Java heap) beyond the original 16 MB SDRAM (dev/exthp.c).
 * On when EL71_EXTHEAP_MB is set and not 0.  Two modes (EL71_EXTHEAP_MODE):
 *  - big (default): one heap that grows on demand in two arenas of reserved host address space,
 *    80100000-8FFFFFFF and 90100000-9FFFFFFF (510 MB VA; the first MB of each 256 MB is skipped: the LGP decoder
 *    GetLangMesIntoWS reads bits 16..27 of an id as the LGP group 0..5).  The limit is real memory: an ELF gets
 *    what Linux has available (MemAvailable) minus EL71_EXTHEAP_RESERVE_MB (default 48) minus what ELFs already
 *    allocated but did not touch yet; GetFreeRamAvail of an ELF reports exactly that.  EL71_EXTHEAP_MB is only
 *    the on switch here; EL71_EXTHEAP_MAX_MB (default 0 = none) caps the heap.  ElfPack's own "is it a RAM
 *    pointer" tests (top nibble == A: LGP-as-string A00788D4, picture-as-path A007A978) are widened to 80000000-
 *    AFFFFFFF by patches/ramheap_EL71v45.vkp.
 *  - windows: the old fixed windows A9100000-ABFFFFFF (47 MB) + AD800000-AFFFFFFF (40 MB), EL71_EXTHEAP_MB <= 87.
 * ELF library calls (swilib malloc 0x14, mfree 0x15, calloc 0x92, realloc 0xBA, GetFreeRamAvail 0x5F,
 * malloc_adr/mfree_adr) from RAM code are served from it on the host; firmware code in flash keeps the firmware
 * heap.  A firmware mfree() of an ext pointer (GUI or message an ELF malloc'ed and the firmware frees) is caught at
 * its "MemSysFreeInvalMemPtr" svc 2 (A0092DA0) and freed here. */
#pragma once
#include "el71.h"
#include "trap.h"

#define EXTHP_NAR 2
extern uint32_t exthp_size;                       /* total mapped (grown) bytes of both arenas, 0 = off */
extern uint32_t exthp_lo[EXTHP_NAR], exthp_sz[EXTHP_NAR];   /* arena base / bytes mapped so far (grows in big mode) */
static inline bool exthp_owns(uint32_t p) { return p - exthp_lo[0] < exthp_sz[0] || p - exthp_lo[1] < exthp_sz[1]; }

/* swi.c: serve swilib number `num` (r0..r3 = args); true -> r0/pc already set (pc = ret, Thumb per `thumb`) */
bool exthp_swi(cpu_regs_t *r, uint32_t num, uint32_t ret, bool thumb);
/* what an ELF's GetFreeRamAvail returns (0 when off): big mode = honest headroom (see above), windows = free bytes;
 * rsvc OVL_INFO (thread F) */
uint32_t exthp_free(void);
/* swi.c: svc 2 site inside the firmware free (A0092DA0) with r4 = ptr-12 -> free it and return from A0092D84 */
bool exthp_fw_free_sexit(cpu_regs_t *r, uint32_t site);
