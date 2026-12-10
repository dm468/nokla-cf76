/* hle.h — HLE slot table at 0x0F000000 (DESIGN §2.2, §3.4).
 *
 * The image (tools/mkimage.py) patches each HLE'd firmware function entry into `ldr pc,[pc,#-4]; .word SLOT`
 * (Thumb: `bx pc; nop` + the same), SLOT = 0x0F000000 + 8*n.  The runner writes every slot at start as
 * `ldr pc,[pc,#-4]; .word entry`, so the image does not depend on runner addresses.
 *
 * Two kinds of stubs:
 *  - generic (default): void fn(cpu_regs_t *r).  hle_asm.S saves all guest regs into a frame on the HOST stack
 *    of thread F, runs fn there (deep stacks / libc ok — firmware stacks can be 256 bytes), then restores every
 *    register from the frame and continues at r->r[15] (bit0 = Thumb).  On entry r->r[15] = r->r[14] = return
 *    address, r->r[12] is NOT the guest value (ip is used for the slot number; it is caller-clobbered in AAPCS).
 *    Return a value: r->r[0] = v.  Context switch: rewrite r->r[0..15]/cpsr freely.
 *    HLE_GUESTSTACK runs fn on the guest stack instead (only for tiny leaf stubs).
 *  - HLE_DIRECT: the slot word points straight at a C function with AAPCS ABI, e.g.
 *    uint32_t irq_save(void).  Runs on the guest stack, ~0.01 us.  Only for leaf code using < 64 bytes stack.
 *
 * Stubs register by NAME without editing main.c:
 *     static void tct_schedule(cpu_regs_t *r) { ... }
 *     HLE_STUB("TCT_Schedule", tct_schedule, 0);
 * hle_load_tsv() binds slot numbers from patches/hle.tsv (columns: addr mode slot name ...) to these names.
 * Calling an unbound slot logs the slot/name/lr and stops the guest.
 *
 * Slots 496..511 are reserved for the runner (511 = return-to-host used by hle_call_guest;
 * 498 = hle_periph.c: return from a dma_start (A0547824) guest callback; 502 = fsimport.c; 496 = dev/simdd.c (SIM
 * driver callback return);
 * 499..501 = dev/flash.c: HLE of the RAM flash driver loops (patched in RAM at run time, see flash.c);
 * 508..510 = nucleus.c: system context, protect retry, HISR return — see nucleus.h;
 * 503..507 = irqdeliver.c (M1-T5): NU_Sleep probe return, async IRQ entry, type-2/type-1 handler return, tick hook
 * return — see vic.h). */
#pragma once
#include "el71.h"

typedef void (*hle_fn)(cpu_regs_t *r);

enum {
    HLE_GUESTSTACK = 1u << 0,   /* generic stub, but run on the guest stack */
    HLE_DIRECT     = 1u << 1,   /* fn is a plain AAPCS C function, slot jumps straight to it */
    HLE_NOCOUNT    = 1u << 2,   /* do not count calls (hot leaf stubs) */
};

#define HLE_SLOT_RESERVED_LO 496
#define HLE_SLOT_RET_HOST    511

typedef struct hle_stub {
    const char *name;
    void *fn;            /* hle_fn, or any C function for HLE_DIRECT */
    unsigned flags;
} hle_stub_t;

#define HLE_CAT2(a, b) a##b
#define HLE_CAT(a, b) HLE_CAT2(a, b)
#define HLE_STUB(name_, fn_, flags_)                                                                             \
    static const hle_stub_t HLE_CAT(el71_hle_, __LINE__) __attribute__((used, section("el71_hle"), aligned(4))) = \
        { (name_), (void *)(fn_), (flags_) }

void hle_init(void);                          /* map slot page, point all slots at "unbound" */
int  hle_load_tsv(const char *path);          /* returns number of bound slots, -1 if file missing */
int  hle_bind(unsigned slot, const char *stub_name);               /* by registered name */
int  hle_bind_fn(unsigned slot, void *fn, unsigned flags, const char *name);
const hle_stub_t *hle_find_stub(const char *name);
uint32_t hle_slot_addr(unsigned slot);
int  hle_slot_of_addr(uint32_t addr);         /* -1 if not a slot address */
const char *hle_slot_name(unsigned slot);
void hle_dump_counts(int lvl);

/* Run guest code from the host: call guest function pc (bit0 = Thumb) with up to 4 args on guest stack sp,
 * returns r0 when it returns (lr = return-to-host slot).  Nestable.  Used by tests and later by host code
 * that needs to call firmware functions. */
uint32_t hle_call_guest(uint32_t pc, const uint32_t *args, int nargs, uint32_t sp);

/* Enter the guest with a full register set and never come back (boot).  Firmware exit = runner_exit(). */
NORETURN void hle_enter_guest(const cpu_regs_t *r);

/* --- internals shared with hle_asm.S --- */
extern uint32_t hle_host_sp;                   /* top of free host stack for HLE frames (thread F) */
extern void *hle_slot_fn[HLE_NSLOTS];          /* generic handler per slot */
extern uint8_t hle_slot_flags[HLE_NSLOTS];
/* guest VFP state (elfs built with VFP; the firmware has none): d0-d15 (32 words) + FPSCR, captured by hle_asm.S
 * when a stub is entered from guest code and reloaded when it returns to guest code; nucleus.c keeps one copy per
 * Nucleus thread (nu_vfp_suspend / dispatch) */
#define HLE_VFP_WORDS 34
extern uint32_t hle_guest_vfp[HLE_VFP_WORDS];
extern volatile uint32_t hle_depth;            /* >0 while a generic stub runs (async IRQ: defer) */
