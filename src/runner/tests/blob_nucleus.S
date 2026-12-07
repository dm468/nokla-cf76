@ tests/blob_nucleus.S — guest code for test_nucleus.c: two Nucleus "tasks" (ARM) and a HISR (Thumb) switching
@ through the HLE'd TCT stubs (slots as in patches/hle.tsv).  Absolute addresses below must match test_nucleus.c.
        .syntax unified
        .arch armv5te
        .text
        .align 4

        .equ SLOT_BASE, 0x0F000000
        .equ S_CTL_TO_SYS, SLOT_BASE + 8*5
        .equ S_PROTECT,    SLOT_BASE + 8*7
        .equ S_UNPROTECT,  SLOT_BASE + 8*8
        .equ S_ACT_HISR,   SLOT_BASE + 8*14
        .equ S_IRQ_SAVE,   SLOT_BASE + 8*32
        .equ S_IRQ_REST,   SLOT_BASE + 8*33
        .equ S_GET_CPSR,   SLOT_BASE + 8*21
        .equ S_TEST_IRQ,   SLOT_BASE + 8*300
        .equ S_TEST_PROBE, SLOT_BASE + 8*301
        .equ S_RET_HOST,   SLOT_BASE + 8*511
        .equ TCB_A, 0xA8500000
        .equ TCB_B, 0xA8500200
        .equ HCB_H, 0xA8500400
        .equ PROT,  0xA8500600
        .equ LOGIDX, 0xA8500700
        .equ LOGBUF, 0xA8500704
        .equ EXEC_TASK, 0xA8D95BA4

        .macro CALL slot
        ldr     ip, =\slot
        blx     ip
        .endm
        .macro LOGC ch
        mov     r0, #\ch
        bl      logc
        .endm
        .macro SETREGS base
        mov     r4, #\base + 4
        mov     r5, #\base + 5
        mov     r6, #\base + 6
        mov     r7, #\base + 7
        mov     r8, #\base + 8
        mov     r9, #\base + 9
        mov     r10, #\base + 10
        mov     r11, #\base + 11
        .endm
        @ r0 = ok_char if r4..r11 == base+4.. else bad_char (clobbers r1)
        .macro CHKREGS base, okc, badc
        mov     r0, #\badc
        cmp     r4, #\base + 4
        cmpeq   r5, #\base + 5
        cmpeq   r6, #\base + 6
        cmpeq   r7, #\base + 7
        cmpeq   r8, #\base + 8
        cmpeq   r9, #\base + 9
        cmpeq   r10, #\base + 10
        cmpeq   r11, #\base + 11
        moveq   r0, #\okc
        bl      logc
        .endm

        .global nb_start, nb_end, nb_task_a, nb_task_b, nb_hisr_h, nb_mask
nb_start:
        .arm
@ append r0 (char) to the log; preserves everything but r0-r3, ip
logc:   ldr     r1, =LOGIDX
        ldr     r2, [r1]
        add     r3, r1, #4
        strb    r0, [r3, r2]
        add     r2, r2, #1
        str     r2, [r1]
        bx      lr

nb_task_a:
        ldr     r1, =0x1111
        cmp     r0, r1                  @ r0 comes from the initial type-1 frame
        movne   r0, #'x'
        moveq   r0, #'a'
        bl      logc
        SETREGS 0xA0
        ldr     r0, =HCB_H
        CALL    S_ACT_HISR
        ldr     r0, =HCB_H
        CALL    S_ACT_HISR              @ activation count 2
        ldr     r0, =PROT
        CALL    S_PROTECT
        LOGC    'p'
        CALL    S_CTL_TO_SYS            @ HISR runs twice, then back here (protection released)
        CHKREGS 0xA0, 'A', 'X'
        ldr     r0, =PROT
        CALL    S_PROTECT
        LOGC    'P'
        mov     r0, #0x10
        mov     r1, #0x11
        mov     r2, #0x12
        mov     r3, #0x13
        cmp     r0, r0                  @ Z=1 C=1
        CALL    S_TEST_IRQ              @ host: IRQ enter, EXEC_TASK=B, IRQ exit -> B runs; A keeps PROT
        bne     1f
        bcc     1f
        cmp     r0, #0x10
        cmpeq   r1, #0x11
        cmpeq   r2, #0x12
        cmpeq   r3, #0x13
        bne     1f
        CHKREGS 0xA0, 'I', 'Y'
        b       2f
1:      LOGC    'Y'
2:      CALL    S_UNPROTECT             @ B waits for PROT -> control to system, B gets it
        LOGC    'r'
        ldr     r0, =0x600D
        ldr     pc, =S_RET_HOST

nb_task_b:
        LOGC    'b'
        SETREGS 0xB0
        ldr     r0, =PROT
        CALL    S_PROTECT               @ owned by A: B blocks, A runs (Schedule_Protected)
        CHKREGS 0xB0, 'q', 'Z'
        CALL    S_UNPROTECT
        ldr     r1, =EXEC_TASK
        ldr     r0, =TCB_A
        str     r0, [r1]
        CALL    S_CTL_TO_SYS
        LOGC    'E'                     @ never resumed in this test
        ldr     pc, =S_RET_HOST

@ HISR entry (Thumb): probe mode, log 'h'
        .thumb
        .thumb_func
nb_hisr_h:
        push    {r4, lr}
        ldr     r4, =S_TEST_PROBE
        blx     r4
        movs    r0, #'h'
        blx     logc
        pop     {r4, pc}

        .arm
@ mask helpers: returns (irq_save result << 16) | (get_cpsr after & 0xFF) << 8 | (get_cpsr after restore & 0xFF)
nb_mask:
        push    {r4, r5, lr}
        CALL    S_IRQ_SAVE
        mov     r4, r0
        CALL    S_GET_CPSR
        and     r5, r0, #0xFF
        mov     r0, r4
        CALL    S_IRQ_REST
        CALL    S_GET_CPSR
        and     r0, r0, #0xFF
        orr     r0, r0, r5, lsl #8
        orr     r0, r0, r4, lsl #16
        pop     {r4, r5, pc}
        .ltorg
nb_end:
        .section .note.GNU-stack,"",%progbits
