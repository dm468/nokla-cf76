@ tests/blob_flash.S — guest code for test_flash.c: real loads/stores that fault into the CFI model.
        .syntax unified
        .arch armv5te
        .text
        .align 4
        .global fb_start, fb_end, fb_strh, fb_ldrh, fb_cmd_read, fb_ldr
fb_start:
        .arm
fb_strh:                        @ (addr, val)
        strh    r1, [r0]
        bx      lr
fb_ldrh:                        @ (addr) -> halfword
        ldrh    r0, [r0]
        bx      lr
fb_cmd_read:                    @ (cmd_addr, cmd, read_addr) -> halfword
        strh    r1, [r0]
        ldrh    r0, [r2]
        bx      lr
fb_ldr:                         @ (addr) -> word
        ldr     r0, [r0]
        bx      lr
fb_end:
