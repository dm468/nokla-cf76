/* swi.c — image trap sites of kind SVC_SWI (svc N >= 5) and SVC_4 (M1-T4, DESIGN §4.1).
 *
 * The user's fullflash patches the SWI vector (ITCM 0x2A4 -> A0078088, ElfPack).  Its semantics, from the
 * disassembly A0078088..A0078108, which this handler reproduces without a mode switch:
 *   - Thumb `svc 0xC7` + next halfword = number (site flag EXT, number in site->arg, return after the halfword);
 *   - table = *(A8F6A490) ?: A0074000;  n = number & ~0x8000;
 *   - n > 0x1000            -> plain return (registers unchanged);
 *   - number & 0x8000       -> r0 = table[n] (address of the entry), return;
 *   - table[n] >= 0xFFFF0000 -> r0 = number, call A00789E8 (unknown-swilib handler) with lr = return address;
 *   - else                  -> tail call table[n] with the caller's r0-r3 and lr = return address (|1 for Thumb).
 * Example at boot: RVCT library init does semihosting `svc 0xAB` (Thumb) -> swilib[0xAB] = A009B810.
 * SVC_4 (Siemens "SPSR := SYS"): continue in SYS mode with the same I/F. */
#include "trap.h"
#include "vcpu.h"
#include "log.h"
#include "exthp.h"

#define SWILIB_PTR   0xA8F6A490u
#define SWILIB_FLASH 0xA0074000u
#define SWI_BAD      0xA00789E8u

uint64_t swi_calls;

static int site_swi(cpu_regs_t *r, const trap_site_t *site)
{
    bool thumb = site->flags & SITEF_THUMB;
    unsigned isz = (site->flags & SITEF_EXT) ? 4 : thumb ? 2 : 4;
    uint32_t num = site->arg, ret = site->addr + isz;
    uint32_t tbl = *(volatile uint32_t *)(uintptr_t)SWILIB_PTR;
    if (!tbl) tbl = SWILIB_FLASH;
    uint32_t n = num & ~0x8000u;
    swi_calls++;
    if (n > 0x1000) { r->r[15] = ret; return TRAP_DONE; }
    if (exthp_size && exthp_swi(r, num, ret, thumb)) return TRAP_DONE;     /* EL71_EXTHEAP_MB (dev/exthp.c) */
    uint32_t fn = *(volatile uint32_t *)(uintptr_t)(tbl + 4 * n);
    if (num & 0x8000u) {
        r->r[0] = fn;
        r->r[15] = ret;
        return TRAP_DONE;
    }
    r->r[14] = ret | (thumb ? 1 : 0);
    if (fn >= 0xFFFF0000u) {
        if (log_once(0x5357000000000000ull | num)) LOGW("swi", "svc %#x at %08x: swilib entry %08x empty", num, site->addr, fn);
        r->r[0] = num;
        fn = SWI_BAD;
    }
    LOGT("swi", "svc %#x at %08x -> %08x", num, site->addr, fn);
    if (log_once(0x5357100000000000ull | site->addr))
        LOGD("swi", "svc %#x at %08x (%s) -> swilib %08x", num, site->addr, thumb ? "thumb" : "arm", fn);
    r->r[15] = fn & ~1u;
    if (fn & 1) r->cpsr |= CPSR_T;
    else r->cpsr &= ~CPSR_T;
    return TRAP_DONE;
}

static int site_svc4(cpu_regs_t *r, const trap_site_t *site)
{
    vcpu_write_control(r, (vcpu.cpsr & PSR_IF) | MODE_SYS);
    r->r[15] = site->addr + ((site->flags & SITEF_THUMB) ? 2 : 4);
    return TRAP_DONE;
}

/* SVC_SEXIT sites (M1-T10).  Original SWI handler ITCM 0x278: svc 2 = fatal (bl 0x7E0, the code after it calls
 * SExit A04D319C); svc 3 = "warning": A04D326C returns *(A8D94EE8+4); if it is 1 the warning is fatal like svc 2,
 * else the handler only records it (A04D3598/34E4/350C) and returns; the caller then calls A04D3278, which also
 * goes to SExit only when that flag is set.  So svc 3 with the flag clear is NOT an SExit on the phone: log and go on. */
#define SEXIT_FATAL_FLAG 0xA8D94EECu
uint64_t svc3_warnings;
static int site_sexit(cpu_regs_t *r, const trap_site_t *site)
{
    if (site->arg == 2 && exthp_size && exthp_fw_free_sexit(r, site->addr)) return TRAP_DONE;   /* ext ptr freed */
    if (site->arg != 3) return TRAP_UNHANDLED;                     /* svc 2: guest_fatal path in trap.c */
    if (*(volatile uint32_t *)(uintptr_t)SEXIT_FATAL_FLAG) return TRAP_UNHANDLED;
    svc3_warnings++;
    if (log_once(0x5333000000000000ull | site->addr))
        LOGW("swi", "svc 3 (firmware warning, non-fatal) at %08x lr=%08x r0=%08x", site->addr, r->r[14], r->r[0]);
    r->r[15] = site->addr + ((site->flags & SITEF_THUMB) ? 2 : 4);
    return TRAP_DONE;
}

void swi_init(void)
{
    trap_register_site_kind(SITE_SVC_SEXIT, site_sexit);
    trap_register_site_kind(SITE_SVC_SWI, site_swi);
    trap_register_site_kind(SITE_SVC_4, site_svc4);
}
