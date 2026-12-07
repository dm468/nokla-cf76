@ tests/blob_irq.S — guest code for test_irq.c (M1-T5): a Nucleus task spinning with I=0 in plain guest code while
@ host timers (TPU INT0, GPTU1 T0) raise IRQs that must arrive asynchronously; a type-2 handler that counts per
@ line and clears the device request.  Addresses must match test_irq.c.
        .syntax unified
        .arch armv5te
        .text
        .align 4

        .equ S_RET_HOST, 0x0F000000 + 8*511
        .equ CNT,     0xA8680000            @ u32 per IRQ line
        .equ CTL,     0xA8680400            @ [0] want_119 [1] want_100 [2] abort flag (host watchdog) [3] loops
        .equ TPU_SRC0,  0xF64000F8
        .equ GPTU1_SRC7, 0xF4A000FC

        .global ib_start, ib_end, ib_task, ib_handler
ib_start:
        .arm
@ type-2 handler: r0 = line
ib_handler:
        ldr     r1, =CNT
        ldr     r2, [r1, r0, lsl #2]
        add     r2, r2, #1
        str     r2, [r1, r0, lsl #2]
        cmp     r0, #119
        ldreq   r1, =TPU_SRC0
        cmp     r0, #100
        ldreq   r1, =GPTU1_SRC7
        ldr     r2, [r1]                    @ MMIO (trap) unless neither matched (then harmless SDRAM read)
        orr     r2, r2, #0x4000             @ CLRR
        cmp     r0, #119
        cmpne   r0, #100
        streq   r2, [r1]
        bx      lr

@ task: spin until both counters reach their targets (or the host watchdog sets abort), registers checked
ib_task:
        ldr     r4, =0x44440004
        mov     r5, #0
        ldr     r6, =0x66660006
        ldr     r7, =0x77770007
        ldr     r8, =0x88880008
        ldr     r9, =0x99990009
        ldr     r10, =0xAAAA000A
        ldr     r11, =0xBBBB000B
        ldr     r12, =CTL
1:      add     r5, r5, #1
        str     r5, [r12, #12]
        ldr     r0, [r12, #8]
        cmp     r0, #0
        bne     3f                          @ watchdog
        ldr     r1, =CNT
        ldr     r2, [r1, #4*119]
        ldr     r3, [r12, #0]
        cmp     r2, r3
        blt     1b
        ldr     r2, [r1, #4*100]
        ldr     r3, [r12, #4]
        cmp     r2, r3
        blt     1b
        mov     r0, #0x6000
        orr     r0, r0, #0x0D
        b       2f
3:      ldr     r0, =0xAB0
2:      ldr     r1, =0x44440004
        cmp     r4, r1
        bne     9f
        ldr     r1, =0x66660006
        cmp     r6, r1
        bne     9f
        ldr     r1, =0x77770007
        cmp     r7, r1
        bne     9f
        ldr     r1, =0x88880008
        cmp     r8, r1
        bne     9f
        ldr     r1, =0x99990009
        cmp     r9, r1
        bne     9f
        ldr     r1, =0xAAAA000A
        cmp     r10, r1
        bne     9f
        ldr     r1, =0xBBBB000B
        cmp     r11, r1
        beq     8f
9:      ldr     r0, =0xBAD
8:      ldr     pc, =S_RET_HOST
        .ltorg
ib_end:
        .section .note.GNU-stack,"",%progbits
