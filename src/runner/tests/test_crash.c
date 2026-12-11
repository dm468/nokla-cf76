/* tests/test_crash.c — crash classification, SExit call-site decoding, symbols, crash screen layout and keys
 * (src/crash.c). */
#define _GNU_SOURCE
#include <string.h>
#include <stdio.h>
#include "test.h"
#include "crash.h"
#include "hle.h"
#include "trap.h"
#include "input.h"
#include "display.h"

#define CODE 0xA80E0000u               /* SDRAM scratch for call sites (below the core tests' guest stack) */

static void put32(uint32_t a, uint32_t v) { *(volatile uint32_t *)(uintptr_t)a = v; }
static void put16(uint32_t a, uint16_t v) { *(volatile uint16_t *)(uintptr_t)a = v; }

TEST(crash_classify)
{
    CHECK_EQ(crash_classify("HLE-SExit: svc 2 (site SVC_SEXIT) r0=00000000", 0), CK_SEXIT);
    CHECK_EQ(crash_classify("wild access to 12345678", 0), CK_DATA_ABORT);
    CHECK_EQ(crash_classify("data abort (SIGBUS, misaligned?) addr=a8000001", 0), CK_DATA_ABORT);
    CHECK_EQ(crash_classify("jump to unmapped address 50000000", 0), CK_PREFETCH_ABORT);
    CHECK_EQ(crash_classify("unknown instruction (signal 4)", 0), CK_UNDEF);
    CHECK_EQ(crash_classify("unhandled coprocessor op CP15 MRC (signal 4)", 0), CK_UNDEF);
    CHECK_EQ(crash_classify("missed svc @a0000000 (syscall 20, r7=20): add the site to mkimage", 0), CK_MISSED_SVC);
    CHECK_EQ(crash_classify("TCT_HISR_Shell: current thread 00000000 is not a HISR", 0), CK_FW_CHECK);
    CHECK_EQ(crash_classify("no system tick for 60 s (EL71 frozen)", 0), CK_HANG);
    CHECK_EQ(crash_classify("RUNNER BUG: signal 11", 0), CK_RUNNER);
    CHECK_EQ(crash_classify("anything", CK_HANG), CK_HANG);         /* the hint wins */
    for (int k = CK_SEXIT; k < CK_NKINDS; k++) CHECK(strlen(crash_kind_title(k)) > 10);
}

TEST(crash_sexit_arm)
{
    /* udf (svc 2); mov r0,#0x99; ldr r1,[pc,#8]; mov r2,#2; mov r3,#7; bl SExit; literal -> module info */
    static const uint32_t code[] = { 0xE7F000F2, 0xE3A00099, 0xE59F1008, 0xE3A02002, 0xE3A03007, 0xEBFFFFFE, CODE + 0x40 };
    for (unsigned i = 0; i < ARRAY_SIZE(code); i++) put32(CODE + 4 * i, code[i]);
    memcpy((void *)(uintptr_t)(CODE + 0x40), "\x00\x42" "crash_tes" "\xF4" "zz", 13);
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[15] = CODE;
    crash_info_t ci;
    memset(&ci, 0, sizeof ci);
    CHECK(crash_sexit_decode(&r, &ci));
    CHECK(ci.sx_ok);
    CHECK_EQ(ci.sx_code, 0x99);
    CHECK_EQ(ci.sx_type, 2);
    CHECK_EQ(ci.sx_param, 7);
    CHECK_EQ(ci.sx_module_id, 0x0042);
    CHECK(!strcmp(ci.sx_module, "crash_test"));
    CHECK(ci.sx_text[0] == 0);
    /* the shape of A05852F4: svc 2; mov r3,#0; mov r2,#2; b tail ... tail: mov r1,r5; mov r0,r6; b; ...; bl SExit */
    static const uint32_t c2[] = { 0xE7F000F2, 0xE3A03000, 0xE3A02002, 0xEA000001, 0xE3A02003, 0xE3A02004,
                                   0xE1A01005, 0xE1A00006, 0xEAFFFFFF, 0xEBFFFFFE };
    for (unsigned i = 0; i < ARRAY_SIZE(c2); i++) put32(CODE + 0x80 + 4 * i, c2[i]);
    memset(&r, 0, sizeof r);
    r.r[15] = CODE + 0x80;
    r.r[5] = CODE + 0x40;
    r.r[6] = 0x123;
    CHECK(crash_sexit_decode(&r, &ci));
    CHECK_EQ(ci.sx_code, 0x123);
    CHECK_EQ(ci.sx_type, 2);
    CHECK_EQ(ci.sx_param, 0);
    CHECK(!strcmp(ci.sx_module, "crash_test"));
    r.r[15] = CODE;
    /* not a call site: an unknown instruction before any BL */
    put32(CODE + 4, 0xE0800001);      /* add r0,r0,r1 (register form: not emulated) */
    CHECK(!crash_sexit_decode(&r, &ci));
}

TEST(crash_sexit_thumb)
{
    /* the firmware's shape (A0090E72): svc 2; movs r2,#2; movs r0,#0x82; ldr r1,[pc]; ldr r3,[pc]; bl */
    const uint32_t y = CODE + 0x100;
    static const uint16_t code[] = { 0xDE02, 0x2202, 0x2082, 0x4902, 0x4B02, 0xF000, 0xF800 };
    for (unsigned i = 0; i < ARRAY_SIZE(code); i++) put16(y + 2 * i, code[i]);
    put32(y + 0x10, y + 0x20);         /* module info */
    put32(y + 0x14, 0xFF90);           /* param */
    memcpy((void *)(uintptr_t)(y + 0x20), "63mopi_gbsmem_\xF3", 15);
    cpu_regs_t r;
    memset(&r, 0, sizeof r);
    r.r[15] = y;
    r.cpsr = CPSR_T;
    crash_info_t ci;
    memset(&ci, 0, sizeof ci);
    CHECK(crash_sexit_decode(&r, &ci));
    CHECK_EQ(ci.sx_code, 0x82);
    CHECK_EQ(ci.sx_type, 2);
    CHECK_EQ(ci.sx_param, 0xFF90);
    CHECK_EQ(ci.sx_module_id, 0x3633);
    CHECK(!strcmp(ci.sx_module, "mopi_gbsmem_s"));
}

extern char cb_start[], cb_end[], a_wild[];   /* tests/blob_core.S (loaded at 0xA8001000 like test_core.c) */

TEST(crash_fatal_capture)
{
    guest_load_blob(0xA8001000u, cb_start, cb_end);
    uint32_t args[3] = { 0, 0, 0 };
    test_arm_fatal();
    CHECK_EQ(hle_call_guest(0xA8001000u + (uint32_t)(a_wild - cb_start), args, 3, 0xA8100000u + 256), TEST_FATAL_RET);
    const crash_info_t *c = crash_last();
    CHECK_EQ(c->kind, CK_DATA_ABORT);
    CHECK(c->has_addr);
    CHECK_EQ(c->addr, 0x12345678);
    CHECK(c->has_regs);
    CHECK_EQ(c->exit_code, 3);
    CHECK(strstr(c->what, "wild access") != NULL);
    CHECK(!strcmp(c->pc_func, "RAM code (ELF or patch)"));
}

TEST(crash_symbols)
{
    const char *p = "build/test-crash-syms.tsv";
    FILE *f = fopen(p, "w");
    CHECK(f != NULL);
    if (!f) return;
    fputs("A0090E34\tMemOTypeNotSupported\nA0090E82\t\nA04D319C\tSExit\n", f);
    fclose(f);
    char b[64];
    CHECK(!strcmp(crash_sym(0xA0090E72, b, sizeof b, p), "MemOTypeNotSupported+0x3e"));
    CHECK(!strcmp(crash_sym(0xA0090E34, b, sizeof b, p), "MemOTypeNotSupported"));
    CHECK(!strcmp(crash_sym(0xA0090E90, b, sizeof b, p), "fun_a0090e82+0xe"));
    CHECK(!strcmp(crash_sym(0xB04D31A0, b, sizeof b, p), "SExit+0x4"));      /* uncached flash alias */
    CHECK(!strcmp(crash_sym(0xA0000010, b, sizeof b, p), ""));               /* before the first function */
    CHECK(!strcmp(crash_sym(0xA8F00000, b, sizeof b, p), "RAM code (ELF or patch)"));
    remove(p);
}

TEST(crash_screen_layout)
{
    static uint16_t pix[LCD_W * LCD_H];
    crash_info_t c;
    memset(&c, 0, sizeof c);
    c.kind = CK_SEXIT;
    c.sx_ok = true;
    c.sx_code = 0x82;
    snprintf(c.sx_module, sizeof c.sx_module, "mopi_gbsmem_s");
    c.has_regs = true;
    c.r.r[15] = 0xA0090E72;
    c.r.r[14] = 0xA0090E35;
    snprintf(c.pc_func, sizeof c.pc_func, "MemOTypeNotSupported+0x3e");
    c.time = 1765000000;
    crash_draw(pix, &c, "/data/local/el71n/out/el71/crash-20261211-140322.txt", 60, true);
    CHECK_EQ(pix[0], (uint16_t)((190 & 0xF8) << 8 | (20 & 0xFC) << 3 | 20 >> 3));    /* title bar */
    CHECK_EQ(pix[(LCD_H - 1) * LCD_W + LCD_W / 2], 0);                                  /* soft key bar */
    int white_left = 0, white_right = 0;
    for (int y = LCD_H - 20; y < LCD_H - 4; y++)
        for (int x = 0; x < 60; x++) {
            if (pix[y * LCD_W + x] == 0xFFFF) white_left++;
            if (pix[y * LCD_W + LCD_W - 1 - x] == 0xFFFF) white_right++;
        }
    CHECK(white_left > 20);            /* "Restart" */
    CHECK(white_right > 20);           /* "Exit" */
    crash_draw(pix, &c, "", -1, false);
    white_left = 0;
    for (int y = LCD_H - 20; y < LCD_H - 4; y++)
        for (int x = 0; x < 60; x++) if (pix[y * LCD_W + x] == 0xFFFF) white_left++;
    CHECK_EQ(white_left, 0);           /* no Restart when the budget is used up */
}

TEST(crash_keys)
{
    CHECK_EQ(crash_key_action(EKEY_SOFT_LEFT, true), 1);
    CHECK_EQ(crash_key_action(EKEY_NAV_CENTER, true), 1);   /* also pad A */
    CHECK_EQ(crash_key_action(EKEY_SEND, true), 1);
    CHECK_EQ(crash_key_action(EKEY_SOFT_RIGHT, true), 2);   /* also pad B */
    CHECK_EQ(crash_key_action(EKEY_END_CALL, true), 2);
    CHECK_EQ(crash_key_action(EKEY_PLAY_PAUSE, true), 2);   /* Nokia back */
    CHECK_EQ(crash_key_action(EKEY_SOFT_LEFT, false), 0);
    CHECK_EQ(crash_key_action(EKEY_5, true), 0);
}
