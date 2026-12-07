/* vcpu.h — virtual ARM926 control state of the guest (DESIGN §4.2, M1-T4).
 *
 * The firmware runs in host user mode, so the real CPSR only carries NZCVQ and T.  Everything the firmware
 * believes about "its" CPSR control field lives here:
 *   vcpu.cpsr bits [4:0] mode, bit 6 F, bit 7 I  (other bits always 0; flags/T stay in cpu_regs_t.cpsr)
 * Reset state is SVC with I=F=1 (0xD3).
 *
 * Mode changes made by the guest itself (inline `msr cpsr_c` sites, set_cpsr A00A33F4) bank r13/r14 (and
 * r8-r12 for FIQ) exactly like an ARM926: the reset code sets up UND/ABT/FIQ/IRQ/SVC/SYS stacks with
 * `msr cpsr_c,#mode; ldr sp,=...` and the banked values survive.  Control-field writes are always honoured, also
 * in USR mode: on the hardware the guest would be in SYS there (svc 0 sequences are NOPs in el71-native.bin).
 *
 * IRQ delivery hooks (implemented by the VIC / IRQ trampoline, M1-T5; weak no-op defaults live in vcpu.c):
 *   vcpu_irq_poll(r)   — called at safe points with the guest registers of the running context, only when
 *                        vcpu.cpsr.I == 0.  If an unmasked IRQ is pending it rewrites r to enter the IRQ (see
 *                        nucleus.h nu_irq_enter/nu_irq_exit) and returns true.
 *   vcpu_irq_pending() — any IRQ pending at the VIC, regardless of the I bit (WFI wake-up condition).
 *   vcpu_wait_event(max_ns) — block thread F until an IRQ may be pending (timer deadline, host event) or
 *                        max_ns elapsed.  Default: run due host timers, sleep until the next deadline (<= max_ns).
 * Safe points in M1-T4: irq_restore/irq_enable/fiq_enable, NU Control/Local_Control/Restore_Interrupts,
 * set_cpsr, msr sites that clear I, TCT_Protect/Unprotect* returns, thread dispatch, WFI exit, scheduler idle. */
#pragma once
#include "el71.h"

#define PSR_MODE 0x1Fu
#define PSR_I    0x80u
#define PSR_F    0x40u
#define PSR_IF   0xC0u
#define MODE_USR 0x10u
#define MODE_FIQ 0x11u
#define MODE_IRQ 0x12u
#define MODE_SVC 0x13u
#define MODE_ABT 0x17u
#define MODE_UND 0x1Bu
#define MODE_SYS 0x1Fu

typedef struct vcpu {
    volatile uint32_t cpsr;        /* mode | I | F (read by the async IRQ path) */
    uint32_t bank_sp[6], bank_lr[6];   /* 0 usr/sys, 1 fiq, 2 irq, 3 svc, 4 abt, 5 und */
    uint32_t fiq_r8_12[5], usr_r8_12[5];
    uint64_t n_msr, n_mrs, n_mode_switch;
} vcpu_t;
extern vcpu_t vcpu;

static inline bool vcpu_irq_masked(void) { return vcpu.cpsr & PSR_I; }

/* full guest-visible CPSR: flags + T from r, control field from vcpu */
static inline uint32_t vcpu_cpsr_full(const cpu_regs_t *r)
{
    return (r->cpsr & (0xF8000000u | CPSR_T)) | (vcpu.cpsr & (PSR_MODE | PSR_IF));
}

/* write the control field (mode/I/F) like `msr cpsr_c` in a privileged mode: banks registers on mode change */
void vcpu_write_control(cpu_regs_t *r, uint32_t c);
/* set mode/I/F without banking (thread dispatch: the frame supplies sp/lr) */
static inline void vcpu_set_control_nobank(uint32_t c) { vcpu.cpsr = c & (PSR_MODE | PSR_IF); }
/* I/F only (no mode change) */
static inline void vcpu_set_if(uint32_t ifbits) { vcpu.cpsr = (vcpu.cpsr & ~PSR_IF) | (ifbits & PSR_IF); }

/* safe point: if I==0 let the IRQ layer deliver into r; returns true if r was redirected */
bool vcpu_safe_point(cpu_regs_t *r);

/* hooks for M1-T5 (weak defaults in vcpu.c) */
bool vcpu_irq_poll(cpu_regs_t *r);
bool vcpu_irq_pending(void);
void vcpu_wait_event(uint64_t max_ns);

/* WFI as on ARM926: wait until an IRQ is pending (even with I=1), bounded by max_ns */
void vcpu_wfi(uint64_t max_ns);

/* idle hooks (M2-T2): run on thread F every time the guest goes idle (WFI stubs, empty scheduler), before the
 * wait; devices with plain-memory register aliases (dev/tpu.c) apply guest writes made without traps here. */
void vcpu_add_idle_hook(void (*fn)(void));
void vcpu_run_idle_hooks(void);

const char *vcpu_mode_name(uint32_t mode);
