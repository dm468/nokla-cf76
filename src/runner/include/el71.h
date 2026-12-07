/* el71.h — common types and the guest memory map of el71-native (DESIGN §2.2).
 *
 * Everything in the runner includes this.  The guest (firmware) runs in the same address space at its native
 * addresses, so a guest address is also a host pointer wherever the region is mapped (see mem.h).
 */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ---- guest register file -------------------------------------------------------------------------------------
 * Layout is identical to struct sigcontext arm_r0..arm_cpsr, so trap handlers view ucontext registers through it
 * without copying, and HLE stubs get the same struct (built by hle_asm.S).
 * r[15] = pc.  For HLE stubs r[15] is the return address (initially = lr, bit0 = Thumb); a stub may change any
 * field (incl. sp/pc) to redirect the guest (context switch).  cpsr: only NZCVQ and T (bit 5) are meaningful to the
 * host; the virtual mode/I/F bits live in vcpu (T4), never in this field. */
typedef struct cpu_regs {
    uint32_t r[16];
    uint32_t cpsr;
} cpu_regs_t;

#define R_SP 13
#define R_LR 14
#define R_PC 15
#define CPSR_T (1u << 5)

/* ---- guest memory map (DESIGN §2.2) ---- */
#define ITCM_BASE      0x00000000u   /* 8 KB, never mappable: shadow buffer + exec redirect (trap.c) */
#define ITCM_SIZE      0x00002000u
#define ITCM_LO_FLASH  0xA12DD5B8u   /* flash copy of ITCM 0x0000..0x0C6F */
#define ITCM_LO_SIZE   0x00000C70u
#define ITCM_HI_OFF    0x00001400u
#define ITCM_HI_FLASH  0xA12DE228u   /* flash copy of ITCM 0x1400..0x183B */
#define ITCM_HI_SIZE   0x0000043Cu
#define DTCM_BASE      0x00002000u
#define DTCM_SIZE      0x00002000u
#define SRAM_BASE      0x00080000u
#define SRAM_SIZE      0x00018000u
#define BROM_BASE      0x00400000u
#define BROM_SIZE      0x00008000u
#define HLE_SLOT_BASE  0x0F000000u   /* 512 x 8 bytes: ldr pc,[pc,#-4]; .word entry */
#define HLE_NSLOTS     512
#define HLE_SLOT_ADDR(n) (HLE_SLOT_BASE + 8u * (uint32_t)(n))
#define HOST_SHARED    0x0F010000u   /* host state visible to guest code (inline thunks), 4 KB */
#define MMIO_ALIAS_DSP 0x0F100000u   /* M2-T2: alias of DSP F6000000 (regs page = MMIO, +0x1000.. shared RAM = memory) */
#define MMIO_ALIAS_TPU 0x0F110000u   /* M2-T2: alias of TPU F6400000 (regs page = MMIO, +0x1000.. TPU RAM = memory) */
#define FLASH_BASE     0xA0000000u
#define FLASH_SIZE     0x04000000u
#define FLASH_ALIAS    0xB0000000u   /* uncached alias, PROT_READ; writes trap -> CFI model */
#define SDRAM_BASE     0xA8000000u
#define SDRAM_SIZE     0x01000000u
#define A9_BASE        0xA9000000u
#define A9_SIZE        0x00004000u
#define VMWIN_BASE     0xAC000000u   /* firmware VM window, pages placed by shadow MMU (mmu.c, T3) */
#define VMWIN_SIZE     0x01800000u
#define MMIO_LO        0xBF000000u   /* everything >= this faults and goes to the MMIO registry */
#define GUEST_ENTRY    0xA0090000u   /* OS reset entry, ARM */

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define UNUSED __attribute__((unused))
#define NORETURN __attribute__((noreturn))
#define PRINTF(a, b) __attribute__((format(printf, a, b)))

/* runner-wide options (main.c fills them, everyone may read) */
typedef struct el71_opts {
    const char *image;     /* --image: flash image (el71-native.bin) */
    const char *hle_tsv;   /* --hle: patches/hle.tsv */
    const char *png_dir;   /* --png DIR */
    const char *ipc_addr;  /* --ipc HOST:PORT */
    const char *log_path;  /* --log FILE */
    uint32_t entry;        /* --entry, default GUEST_ENTRY */
    int headless;          /* --headless */
    int ptimer;            /* main.c: 1 = timer deadlines via a POSIX timer to thread F (irqdeliver.c, M2-T2) */
    int sexit_warn;        /* --sexit=warn: continue after svc 3 style SExit */
    int seccomp;           /* --seccomp: install svc safety net (phone) */
    int top_n;             /* --top N: trap PC counters dumped at exit */
    int vtime;             /* --vtime: virtual time = CPU time of thread F + skipped idle (M1-T5) */
    int sync_irq_only;     /* --sync-irq-only: IRQs only at safe points, no async delivery (M1-T5) */
} el71_opts_t;
extern el71_opts_t g_opts;

/* host text range (linker symbols), used to tell guest faults from runner bugs */
bool host_pc(uint32_t pc);
