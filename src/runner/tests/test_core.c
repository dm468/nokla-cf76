/* tests/test_core.c — M1-T2 acceptance: MMIO decode (ARM/Thumb), ITCM shadow + exec redirect, HLE slots on a
 * 256-byte guest stack, udf/SExit, unknown insn stop, PNG, timers, device registry. */
#define _GNU_SOURCE
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/mman.h>
#include "test.h"
#include "mem.h"
#include "dev.h"
#include "hle.h"
#include "trap.h"
#include "decode.h"
#include "timers.h"
#include "display.h"
#include "irq.h"
#include "input.h"
#include "nucleus.h"

extern char cb_start[], cb_end[];
extern char a_ldr[], a_str[], a_ldrb[], a_strb[], a_ldrh[], a_strh[], a_ldrsh[], a_ldrsb[], a_ldr_wb[], a_ldr_reg[],
    a_ldm[], a_stmdb[], a_ldrd[], a_strd[], a_swp[], a_ldm_pc[], a_itcm_fn[], a_itcm_fn_end[], a_callreg[],
    a_hle_call[], a_hle_direct[], a_hle_unbound[], a_hle_redirect[], a_hle_nested[], a_ret42[], a_hle_vfp[], a_udf123[], a_mrc[],
    a_wild[], t_ldr[], t_str[], t_ldrb[], t_strh[], t_ldrh[], t_ldr_reg[], t_ldrsh_reg[], t_strb_reg[], t_ldmia[],
    t_stmia[], t_push_pop[], t_hle_call[], t_udf42[];

#define BLOB 0xA8001000u              /* guest code in SDRAM */
#define GSTACK_LO 0xA8100000u         /* 256-byte guest stack with canaries around it */
#define GSTACK_HI (GSTACK_LO + 256)
#define DEV 0xF7F00000u               /* test device (unused PMB8876 window) */

static bool loaded;
/* Thumb function symbols already carry bit0 when referenced from C */
static uint32_t G(const char *sym, bool thumb) { return (BLOB + ((uint32_t)(sym - cb_start) & ~1u)) | (thumb ? 1 : 0); }

static void canaries_set(void)
{
    for (uint32_t a = GSTACK_LO - 64; a < GSTACK_LO; a += 4) *(uint32_t *)(uintptr_t)a = 0xCA11AB1E;
    for (uint32_t a = GSTACK_HI; a < GSTACK_HI + 64; a += 4) *(uint32_t *)(uintptr_t)a = 0xCA11AB1E;
}
static bool canaries_ok(void)
{
    for (uint32_t a = GSTACK_LO - 64; a < GSTACK_LO; a += 4) if (*(uint32_t *)(uintptr_t)a != 0xCA11AB1E) return false;
    for (uint32_t a = GSTACK_HI; a < GSTACK_HI + 64; a += 4) if (*(uint32_t *)(uintptr_t)a != 0xCA11AB1E) return false;
    return true;
}

static uint32_t call(const char *sym, bool thumb, uint32_t a0, uint32_t a1, uint32_t a2)
{
    if (!loaded) { guest_load_blob(BLOB, cb_start, cb_end); loaded = true; }
    uint32_t args[3] = { a0, a1, a2 };
    canaries_set();
    uint32_t v = hle_call_guest(G(sym, thumb), args, 3, GSTACK_HI);
    CHECK(canaries_ok());
    return v;
}

/* ---- test device: 64-word register file with access log ---- */
static uint32_t devw[64];
static unsigned dev_reads, dev_writes, last_size;
static uint32_t td_read(void *o, uint32_t off, unsigned size)
{
    dev_reads++;
    last_size = size;
    uint32_t v = devw[off >> 2];
    return size == 4 ? v : (v >> ((off & 3) * 8)) & (size == 2 ? 0xFFFF : 0xFF);
}
static void td_write(void *o, uint32_t off, uint32_t val, unsigned size)
{
    dev_writes++;
    last_size = size;
    uint32_t *p = &devw[off >> 2];
    unsigned sh = (off & 3) * 8;
    uint32_t m = size == 4 ? 0xFFFFFFFFu : ((size == 2 ? 0xFFFFu : 0xFFu) << sh);
    *p = (*p & ~m) | ((val << sh) & m);
}
static const mmio_ops_t td_ops = { td_read, td_write };
static int td_init(void) { return mmio_map(DEV, 0x100, &td_ops, NULL, "testdev"); }
EL71_DEVICE(testdev, .init = td_init, .prio = 10);

static void dev_preset(void)
{
    for (int i = 0; i < 64; i++) devw[i] = 0x01000000u * i + 0x100u * i + i;
    devw[0] = 0x100;
    devw[1] = 0x8081F2F3;
    devw[2] = 0x20000;
    dev_reads = dev_writes = 0;
}

TEST(registry)
{
    CHECK(mmio_find(DEV) != NULL);
    CHECK(mmio_find(DEV + 0xFF) != NULL);
    CHECK(mmio_find(DEV + 0x100) == NULL);
    CHECK_EQ(mmio_fold(0xFFF00010u), 0xF7F00010u);
    CHECK(mmio_map(DEV + 0x80, 0x10, &td_ops, NULL, "overlap") != 0);
    uint32_t *rf = mmio_map_regfile(0xF7F10000u, 0x40, "rf", NULL);
    CHECK(rf != NULL);
    uint32_t v = 0;
    CHECK(bus_write(0xF7F10004u, 2, 0xBEEF) && bus_read(0xF7F10004u, 4, &v));
    CHECK_EQ(v, 0xBEEF);
    CHECK(hle_find_stub("test_add") != NULL);
}

TEST(arm_mmio)
{
    dev_preset();
    CHECK_EQ(call(a_ldr, 0, DEV, 0, 0), 0x100);
    call(a_str, 0, DEV, 0x11223344, 0);
    CHECK_EQ(devw[1], 0x11223344);
    devw[1] = 0x8081F2F3;
    CHECK_EQ(call(a_ldrb, 0, DEV + 4, 0, 0), 0xF2);
    CHECK_EQ(last_size, 1);
    call(a_strb, 0, DEV + 8, 0xAB, 0);
    CHECK_EQ(devw[2], 0x00AB0000u);
    CHECK_EQ(call(a_ldrh, 0, DEV + 4, 0, 0), 0x8081);
    CHECK_EQ(last_size, 2);
    call(a_strh, 0, DEV + 8, 0x1234CAFE, 0);
    CHECK_EQ(devw[3], (0x03030303u & 0xFFFF) | 0xCAFE0000u);
    CHECK_EQ(call(a_ldrsh, 0, DEV + 6, 0, 0), 0xFFFF8081u);
    CHECK_EQ(call(a_ldrsb, 0, DEV + 4, 0, 0), 0xFFFFFF80u);
    dev_preset();
    CHECK_EQ(call(a_ldr_wb, 0, DEV, 0, 0), 8 + 0x100 + 0x20000);
    CHECK_EQ(call(a_ldr_reg, 0, DEV, 5, 0), devw[5]);
    CHECK_EQ(call(a_ldm, 0, DEV, 0, 0), 0x100 + 0x8081F2F3u + 0x20000);
    CHECK_EQ(call(a_stmdb, 0, DEV + 0x40, 0x5000, 0), DEV + 0x40 - 12);
    CHECK(devw[13] == 0x5000 && devw[14] == 0x5001 && devw[15] == 0x5002);
    CHECK_EQ(call(a_ldrd, 0, DEV, 0, 0), devw[3] - devw[2]);
    call(a_strd, 0, DEV, 0x700, 0);
    CHECK(devw[4] == 0x700 && devw[5] == 0x710);
    devw[0] = 0x31337;
    CHECK_EQ(call(a_swp, 0, DEV, 0x4242, 0), 0x31337);
    CHECK_EQ(devw[0], 0x4242);
    /* LDM {r1, pc} from MMIO: pc = a_ret42 (ARM) */
    devw[1] = G(a_ret42, 0);
    CHECK_EQ(call(a_ldm_pc, 0, DEV, 0, 0), 42);
    /* mirror F8..FF -> F0..F7 */
    dev_preset();
    CHECK_EQ(call(a_ldr, 0, DEV | 0x08000000u, 0, 0), 0x100);
    /* unknown MMIO: read 0, write ignored, no stop */
    test_arm_fatal();
    CHECK_EQ(call(a_ldr, 0, 0xF5F5F000u, 0, 0), 0);
    call(a_str, 0, 0xF5F5F000u, 1, 0);
    CHECK_EQ(test_fatal_count, 0);
    CHECK(trap_total(TK_MMIO) > 20);
}

TEST(thumb_mmio)
{
    dev_preset();
    CHECK_EQ(call(t_ldr, 1, DEV, 0, 0), 0x8081F2F3u);
    call(t_str, 1, DEV, 0x5A5A5A5A, 0);
    CHECK_EQ(devw[2], 0x5A5A5A5A);
    CHECK_EQ(call(t_ldrb, 1, DEV, 0, 0), 0xF2);
    call(t_strh, 1, DEV, 0xBEEF, 0);
    CHECK_EQ(devw[2] >> 16, 0xBEEF);
    CHECK_EQ(call(t_ldrh, 1, DEV + 4, 0, 0), 0x8081);
    dev_preset();
    CHECK_EQ(call(t_ldr_reg, 1, DEV, 8, 0), 0x20000);
    CHECK_EQ(call(t_ldrsh_reg, 1, DEV, 6, 0), 0xFFFF8081u);
    call(t_strb_reg, 1, DEV, 13, 0x77);
    CHECK_EQ((devw[3] >> 8) & 0xFF, 0x77);
    dev_preset();
    CHECK_EQ(call(t_ldmia, 1, DEV, 0, 0), 0x100 + 0x8081F2F3u + 8);
    CHECK_EQ(call(t_stmia, 1, DEV + 0x20, 0x900, 0), DEV + 0x28);
    CHECK(devw[8] == 0x900 && devw[9] == 0x901);
    CHECK_EQ(call(t_push_pop, 1, DEV + 0x80, 0x10, 0), 0x10 + 0x17);
    CHECK(devw[30] == 0x10 && devw[31] == 0x17);
}

/* no image in tests: fake the flash copies of ITCM with a small RWX mapping */
static void itcm_copy_setup(void)
{
    static bool mapped;
    if (mapped) return;
    mem_map_anon(0xA12DD000u, 0x2000, PROT_READ | PROT_WRITE | PROT_EXEC, "test-itcm-copy");
    guest_load_blob(ITCM_LO_FLASH + 0x200, a_itcm_fn, a_itcm_fn_end);
    guest_load_blob(ITCM_HI_FLASH + 0x10, a_itcm_fn, a_itcm_fn_end);
    mapped = true;
}

TEST(itcm)
{
    /* data: shadow buffer */
    call(a_str, 0, 0x100, 0xFEEDF00D, 0);
    CHECK_EQ(*(uint32_t *)&itcm_shadow[0x104], 0xFEEDF00D);
    CHECK_EQ(call(a_ldr, 0, 0x104, 0, 0), 0xFEEDF00D);
    CHECK_EQ(call(t_ldrh, 1, 0x104, 0, 0), 0xFEED);
    /* exec redirect: pc < 0x2000 runs the flash copy at A12DD5B8+pc / A12DE228+(pc-0x1400) */
    itcm_copy_setup();
    uint32_t args[2] = { 7, 1 };
    canaries_set();
    CHECK_EQ(hle_call_guest(0x200, args, 2, GSTACK_HI), 22);
    CHECK_EQ(hle_call_guest(0x1410, args, 2, GSTACK_HI), 22);
    CHECK(canaries_ok());
    CHECK_EQ(call(a_callreg, 0, 10, 0x200, 0), 35);       /* blx 0x200 from guest code, return to guest */
    CHECK(trap_total(TK_ITCM_EXEC) >= 3);
    /* outside the copied ranges -> stop */
    test_arm_fatal();
    CHECK_EQ(hle_call_guest(0x1000, args, 2, GSTACK_HI), TEST_FATAL_RET);
    CHECK_EQ(test_fatal_count, 1);
}

/* ---- HLE stubs ---- */
static uint32_t seen_sp, seen_lr;
static void st_add(cpu_regs_t *r)
{
    char big[2048];                       /* deep host stack use: would smash a 256-byte guest stack */
    snprintf(big, sizeof big, "%u %u %u %u", r->r[0], r->r[1], r->r[2], r->r[3]);
    seen_sp = r->r[13];
    seen_lr = r->r[14];
    r->r[0] = r->r[0] + r->r[1] + r->r[2] + r->r[3] + (strlen(big) > 1000 ? 1 : 0);
}
HLE_STUB("test_add", st_add, 0);

static uint32_t direct_mul(uint32_t a, uint32_t b) { return a * b; }
HLE_STUB("test_mul", direct_mul, HLE_DIRECT);

static uint32_t redirect_target;
static void st_redirect(cpu_regs_t *r) { r->r[15] = redirect_target; }
HLE_STUB("test_redirect", st_redirect, 0);

static uint32_t nested_ret;
static void st_nested(cpu_regs_t *r)
{
    uint32_t args[2] = { r->r[0], 1 };
    /* run guest code from inside a stub, on a different guest stack */
    nested_ret = hle_call_guest(0x200, args, 2, GSTACK_LO - 1024);
    r->r[0] = nested_ret + 1000;
}
HLE_STUB("test_nested", st_nested, 0);

/* host code that clobbers every VFP register a guest elf may use (and FPSCR) */
static void st_vfp_clobber(cpu_regs_t *r)
{
    __asm__ volatile("mov r0, #0\n mov r1, #0\n"
                     "vmov d0, r0, r1\n vmov d1, r0, r1\n vmov d2, r0, r1\n vmov d3, r0, r1\n"
                     "vmov d4, r0, r1\n vmov d5, r0, r1\n vmov d6, r0, r1\n vmov d7, r0, r1\n"
                     "vmov d8, r0, r1\n vmov d9, r0, r1\n vmov d10, r0, r1\n vmov d11, r0, r1\n"
                     "vmov d12, r0, r1\n vmov d13, r0, r1\n vmov d14, r0, r1\n vmov d15, r0, r1\n"
                     "vmsr fpscr, r0\n" ::: "r0", "r1", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d8",
                     "d9", "d10", "d11", "d12", "d13", "d14", "d15", "memory");
    r->r[0] = 0;
}
HLE_STUB("test_vfp_clobber", st_vfp_clobber, 0);

TEST(hle_slots)
{
    CHECK_EQ(hle_bind(5, "test_add"), 0);
    CHECK_EQ(hle_bind(6, "test_mul"), 0);
    CHECK_EQ(hle_bind(8, "test_redirect"), 0);
    CHECK_EQ(hle_bind(9, "test_nested"), 0);
    CHECK_EQ(hle_slot_of_addr(HLE_SLOT_ADDR(5)), 5);
    /* ARM caller, generic stub on host stack, 256-byte guest stack */
    uint32_t v = call(a_hle_call, 0, 1, 2, 3);
    CHECK_EQ(v, 6);                       /* bit31: callee-saved clobbered, bit30: sp changed */
    CHECK(seen_sp >= GSTACK_LO && seen_sp < GSTACK_HI);
    CHECK(seen_lr > G(a_hle_call, 0) && seen_lr < G(a_hle_direct, 0));
    /* Thumb caller */
    seen_lr = 0;
    CHECK_EQ(call(t_hle_call, 1, 10, 20, 30), 60);
    CHECK(seen_lr & 1);
    /* direct C stub */
    CHECK_EQ(call(a_hle_direct, 0, 6, 7, 0), 42);
    /* stub rewrites pc (context-switch style) */
    redirect_target = G(a_ret42, 0);
    CHECK_EQ(call(a_hle_redirect, 0, 0, 0, 0), 42);
    /* nested: stub -> guest (ITCM-redirected fn) -> back to stub -> guest */
    itcm_copy_setup();
    CHECK_EQ(call(a_hle_nested, 0, 4, 0, 0), 1000 + 13);
    CHECK_EQ(nested_ret, 13);
    /* guest stack in DTCM (0x2000..0x3FFF): mapped on the phone, shadowed+trapping under qemu-arm, where even
     * hle_asm.S's push/pop on the guest stack go through the decoder */
    {
        uint32_t args[3] = { 100, 200, 300 };
        CHECK_EQ(hle_call_guest(G(a_hle_call, 0), args, 3, 0x3F00), 600);
        CHECK_EQ(hle_call_guest(G(t_hle_call, 1), args, 3, 0x27FC), 600);
    }
    /* VFP: guest d0-d15 + FPSCR survive a stub whose host code clobbers them (elfs built with VFP) */
    {
        CHECK_EQ(hle_bind(10, "test_vfp_clobber"), 0);
        uint32_t seed = 0x1234500, want = 0x00C00000;
        for (int k = 0; k < 32; k++) want ^= seed + k;
        CHECK_EQ(call(a_hle_vfp, 0, seed, 0, 0), want);
    }
    /* per-thread copies (nucleus.c): suspend / resume swap hle_guest_vfp */
    {
        uint32_t save[HLE_VFP_WORDS];
        memcpy(save, hle_guest_vfp, sizeof save);
        for (int k = 0; k < HLE_VFP_WORDS; k++) hle_guest_vfp[k] = 0xA0000000u + k;
        nu_vfp_suspend(0xA8F00010u);
        for (int k = 0; k < HLE_VFP_WORDS; k++) hle_guest_vfp[k] = 0xB0000000u + k;
        nu_vfp_suspend(0xA8F00020u);
        nu_vfp_resume(0xA8F00010u);
        CHECK_EQ(hle_guest_vfp[5], 0xA0000005u);
        nu_vfp_resume(0xA8F00020u);
        CHECK_EQ(hle_guest_vfp[33], 0xB0000021u);
        nu_vfp_resume(0xA8F00030u);       /* a thread without a copy keeps the current one */
        CHECK_EQ(hle_guest_vfp[0], 0xB0000000u);
        memcpy(hle_guest_vfp, save, sizeof save);
    }
    /* unbound slot stops the guest */
    test_arm_fatal();
    CHECK_EQ(call(a_hle_unbound, 0, 0, 0, 0), TEST_FATAL_RET);
    CHECK_EQ(test_fatal_count, 1);
    CHECK(strstr(test_fatal_what, "unbound HLE slot 7") != NULL);
    CHECK_EQ(hle_depth, 0);
}

static int udf_hits;
static int udf123(cpu_regs_t *r, uint32_t imm, bool thumb)
{
    udf_hits++;
    r->r[0] = 0x5555 + imm;
    r->r[15] += thumb ? 2 : 4;
    return TRAP_DONE;
}

TEST(udf_sexit_unknown)
{
    trap_register_udf(0x123, 0x123, udf123, "test");
    CHECK_EQ(call(a_udf123, 0, 0, 0, 0), 0x5555 + 0x123);
    CHECK_EQ(udf_hits, 1);
    test_arm_fatal();
    CHECK_EQ(call(t_udf42, 1, 0, 0, 0), TEST_FATAL_RET);
    CHECK(strstr(test_fatal_what, "SExit: udf #0x42") != NULL);
    test_arm_fatal();
    CHECK_EQ(call(a_mrc, 0, 0, 0, 0), TEST_FATAL_RET);
    CHECK(strstr(test_fatal_what, "CP15 MRC") != NULL);
    test_arm_fatal();
    CHECK_EQ(call(a_wild, 0, 0, 0, 0), TEST_FATAL_RET);
    CHECK(strstr(test_fatal_what, "wild access to 12345678") != NULL);
    /* C8000000..EFFFFFFF: nothing on the bus -> data abort (decode.c), not a silent 0 (user crash 2026-12-11) */
    test_arm_fatal();
    CHECK_EQ(call(a_ldrb, 0, 0xE59FD07Cu, 0, 0), TEST_FATAL_RET);
    CHECK(strstr(test_fatal_what, "wild access to e59fd0") != NULL);
    test_arm_fatal();
    call(a_strb, 0, 0xD0000000u, 1, 0);
    CHECK(strstr(test_fatal_what, "wild access to d000000") != NULL);
    test_arm_fatal();
    CHECK_EQ(call(a_ldrb, 0, 0xC4000000u, 0, 0), 0);          /* below the hole: unknown MMIO still reads 0 */
}

static int fired, got_code = -1, got_down = -1;
static void timer_cb(void *o) { (*(int *)o)++; }
static void key_sink(int c, int dn) { got_code = c; got_down = dn; }

TEST(png_timers_irq_input)
{
    display_t *d = display_get();
    for (int y = 0; y < d->h; y++)
        for (int x = 0; x < d->w; x++) d->pix[y * d->stride + x] = (uint16_t)(((x * 31 / 239) << 11) | ((y * 63 / 319) << 5) | 0x10);
    display_mark_dirty(0, 0, d->w, d->h);
    CHECK_EQ(d->dirty.x1, 240);
    display_frame_done();
    CHECK_EQ(d->dirty.x1, 0);
    CHECK_EQ(display_write_png("build/test-gradient.png"), 0);
    FILE *f = fopen("build/test-gradient.png", "rb");
    unsigned char hdr[8] = { 0 };
    long sz = 0;
    if (f) { if (fread(hdr, 1, 8, f) != 8) hdr[0] = 0; fseek(f, 0, SEEK_END); sz = ftell(f); fclose(f); }
    CHECK(hdr[0] == 0x89 && hdr[1] == 'P');
    CHECK(sz > 240 * 320 * 3);

    htimer_t *t = htimer_new("test", timer_cb, &fired);
    htimer_periodic(t, 1000000);
    usleep(5000);
    timers_run_due();
    CHECK(fired >= 1);
    htimer_stop(t);
    CHECK(!htimer_active(t));   /* other models (RTC, irq monitor) keep their own timers armed (M1-T5) */

    irq_raise(119);
    CHECK(irq_level(119));
    irq_lower(119);
    CHECK(!irq_level(119));

    input_set_sink(key_sink);
    key_event(EKEY_NAV_CENTER, 1);
    CHECK_EQ(input_poll(), 1);
    CHECK(got_code == EKEY_NAV_CENTER && got_down == 1);
    CHECK_EQ(key_from_name("SOFT_LEFT"), EKEY_SOFT_LEFT);
}
