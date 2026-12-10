@ tests/blob_core.S — position-independent ARMv5TE guest code for test_core.c (copied to SDRAM and run there).
        .syntax unified
        .arch armv5te
        .text
        .align 4
        .global cb_start, cb_end
cb_start:
        .arm
@ ---- ARM loads/stores (r0 = base) ----
        .global a_ldr, a_str, a_ldrb, a_strb, a_ldrh, a_strh, a_ldrsh, a_ldrsb, a_ldr_wb, a_ldr_reg
        .global a_ldm, a_stmdb, a_ldrd, a_strd, a_swp, a_ldm_pc
a_ldr:  ldr     r0, [r0]
        bx      lr
a_str:  str     r1, [r0, #4]
        bx      lr
a_ldrb: ldrb    r0, [r0, #1]
        bx      lr
a_strb: strb    r1, [r0, #2]
        bx      lr
a_ldrh: ldrh    r0, [r0, #2]
        bx      lr
a_strh: strh    r1, [r0, #6]
        bx      lr
a_ldrsh: ldrsh  r0, [r0]
        bx      lr
a_ldrsb: ldrsb  r0, [r0, #3]
        bx      lr
@ post-index + pre-index writeback: returns (r3_after - r0) + w0 + w2
a_ldr_wb:
        mov     r3, r0
        ldr     r1, [r3], #4
        ldr     r2, [r3, #4]!
        sub     r0, r3, r0
        add     r0, r0, r1
        add     r0, r0, r2
        bx      lr
a_ldr_reg:
        ldr     r0, [r0, r1, lsl #2]
        bx      lr
@ returns w0 + w1 + w2
a_ldm:  ldmia   r0, {r1, r2, r3}
        add     r0, r1, r2
        add     r0, r0, r3
        bx      lr
@ stmdb r0!, {r1, r2, r3} with r2 = r1+1, r3 = r1+2; returns new base
a_stmdb:
        add     r2, r1, #1
        add     r3, r1, #2
        stmdb   r0!, {r1, r2, r3}
        bx      lr
a_ldrd: ldrd    r2, r3, [r0, #8]
        sub     r0, r3, r2
        bx      lr
a_strd: mov     r2, r1
        add     r3, r1, #0x10
        strd    r2, r3, [r0, #16]
        bx      lr
a_swp:  swp     r2, r1, [r0]
        mov     r0, r2
        bx      lr
@ LDM with pc from MMIO: r0 = base whose word 1 holds a return address (set by the test to lr)
a_ldm_pc:
        ldmia   r0, {r1, pc}

@ ---- ITCM ----
        .global a_itcm_fn, a_itcm_fn_end, a_callreg
@ copied into the flash-copy window; computes r0*3+r1
a_itcm_fn:
        add     r0, r0, r0, lsl #1
        add     r0, r0, r1
        bx      lr
a_itcm_fn_end:
@ call r1(r0, 5) via blx from guest code
a_callreg:
        push    {r4, lr}
        mov     r4, r1
        mov     r1, #5
        blx     r4
        pop     {r4, pc}

@ ---- HLE slots ----
        .global a_hle_call, a_hle_direct, a_hle_unbound, a_hle_redirect, a_hle_nested, a_ret42
@ r0..r3 args; r4..r11 set to magic, preserved check; returns stub r0, bit31 set if callee-saved regs changed,
@ bit30 set if sp changed
a_hle_call:
        push    {r4-r11, lr}
        ldr     r4, =0x44444444
        ldr     r5, =0x55555555
        ldr     r6, =0x66666666
        ldr     r7, =0x77777777
        ldr     r8, =0x88888888
        ldr     r9, =0x99999999
        ldr     r10, =0xAAAAAAAA
        ldr     r11, =0xBBBBBBBB
        mov     r12, sp
        push    {r12}                   @ remember sp
        ldr     r12, =0x0F000000 + 8 * 5
        blx     r12
        pop     {r12}
        cmp     r12, sp
        orrne   r0, r0, #0x40000000     @ (sp check is after pop: equal if stub kept sp)
        ldr     r12, =0x44444444
        cmp     r4, r12
        ldreq   r12, =0x55555555
        cmpeq   r5, r12
        ldreq   r12, =0x66666666
        cmpeq   r6, r12
        ldreq   r12, =0x77777777
        cmpeq   r7, r12
        ldreq   r12, =0x88888888
        cmpeq   r8, r12
        ldreq   r12, =0x99999999
        cmpeq   r9, r12
        ldreq   r12, =0xAAAAAAAA
        cmpeq   r10, r12
        ldreq   r12, =0xBBBBBBBB
        cmpeq   r11, r12
        orrne   r0, r0, #0x80000000
        pop     {r4-r11, pc}
a_hle_direct:                           @ slot 6, direct C function a*b
        push    {r4, lr}
        ldr     r4, =0x0F000000 + 8 * 6
        blx     r4
        pop     {r4, pc}
a_hle_unbound:                          @ slot 7, never bound
        push    {r4, lr}
        ldr     r4, =0x0F000000 + 8 * 7
        blx     r4
        add     r0, r0, #1              @ not reached when the stop is captured
        pop     {r4, pc}
a_hle_redirect:                         @ slot 8: stub rewrites pc to r1 (a_ret42) keeping lr
        push    {r4, lr}
        ldr     r4, =0x0F000000 + 8 * 8
        blx     r4
        pop     {r4, pc}
a_hle_nested:                           @ slot 9: stub calls back into guest a_itcm-like fn via hle_call_guest
        push    {r4, lr}
        ldr     r4, =0x0F000000 + 8 * 9
        blx     r4
        pop     {r4, pc}
a_ret42:
        mov     r0, #42
        bx      lr

@ a_hle_vfp(seed): d0-d15 = seed + 2k / seed + 2k + 1, FPSCR rounding = toward zero, call slot 10 (a stub that
@ clobbers d0-d15 and FPSCR on the host side), return the xor of all 32 words and FPSCR (VFP kept across stubs)
        .global a_hle_vfp
        .fpu    vfp
a_hle_vfp:
        push    {r4-r6, lr}
        vpush   {d8-d15}
        mov     r4, r0
        mov     r1, r4
        add     r2, r4, #1
        vmov    d0, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d1, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d2, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d3, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d4, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d5, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d6, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d7, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d8, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d9, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d10, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d11, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d12, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d13, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d14, r1, r2
        add     r1, r1, #2
        add     r2, r2, #2
        vmov    d15, r1, r2
        ldr     r1, =0x00C00000         @ RMode = round toward zero
        fmxr    fpscr, r1
        ldr     r5, =0x0F000000 + 8 * 10
        blx     r5
        mov     r0, #0
        .irp    n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
        vmov    r1, r2, d\n
        eor     r0, r0, r1
        eor     r0, r0, r2
        .endr
        fmrx    r1, fpscr
        eor     r0, r0, r1
        vpop    {d8-d15}
        pop     {r4-r6, pc}
        .ltorg

@ ---- udf / unknown ----
        .global a_udf123, a_mrc, a_wild
a_udf123:
        .word   0xE7F012F3              @ udf #0x123
        bx      lr
a_mrc:  mrc     p15, 0, r0, c11, c0, 0          @ unmodelled CP15 reg (c1 etc. are emulated by mmu.c since M1-T3)
        bx      lr
a_wild: ldr     r0, =0x12345678
        ldr     r0, [r0]
        bx      lr
        .ltorg

@ ---- Thumb ----
        .thumb
        .global t_ldr, t_str, t_ldrb, t_strh, t_ldrh, t_ldr_reg, t_ldrsh_reg, t_strb_reg, t_ldmia, t_stmia
        .global t_hle_call, t_udf42, t_push_pop
        .thumb_func
t_ldr:  ldr     r0, [r0, #4]
        bx      lr
        .thumb_func
t_str:  str     r1, [r0, #8]
        bx      lr
        .thumb_func
t_ldrb: ldrb    r0, [r0, #5]
        bx      lr
        .thumb_func
t_strh: strh    r1, [r0, #10]
        bx      lr
        .thumb_func
t_ldrh: ldrh    r0, [r0, #2]
        bx      lr
        .thumb_func
t_ldr_reg:
        ldr     r0, [r0, r1]
        bx      lr
        .thumb_func
t_ldrsh_reg:
        ldrsh   r0, [r0, r1]
        bx      lr
        .thumb_func
t_strb_reg:
        strb    r2, [r0, r1]
        bx      lr
        .thumb_func
t_ldmia:                                @ returns w0 + w1 + (writeback delta = 8)
        movs    r3, r0
        ldmia   r3!, {r1, r2}
        subs    r3, r3, r0
        adds    r0, r1, r2
        adds    r0, r0, r3
        bx      lr
        .thumb_func
t_stmia:                                @ stmia r0!, {r1, r2} with r2 = r1 + 1; returns new base
        adds    r2, r1, #1
        stmia   r0!, {r1, r2}
        bx      lr
        .thumb_func
t_push_pop:                             @ r0 = MMIO "stack": push {r1,r2} there then pop into r0,r3; sp restored
        mov     r12, sp
        mov     sp, r0
        adds    r2, r1, #7
        push    {r1, r2}
        pop     {r0, r3}
        mov     sp, r12
        adds    r0, r0, r3
        bx      lr
        .thumb_func
t_hle_call:                             @ Thumb caller -> ARM slot 5 -> back to Thumb
        push    {r4, lr}
        ldr     r4, =0x0F000000 + 8 * 5
        blx     r4
        pop     {r4, pc}
        .thumb_func
t_udf42:
        .short  0xDE42                  @ udf #0x42 (unregistered -> SExit)
        bx      lr
        .align 2
        .ltorg
cb_end:
        .section .note.GNU-stack,"",%progbits
