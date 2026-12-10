@ hle_asm.S — HLE slot entries, generic stub trampoline (guest -> host stack -> C -> guest), guest entry.
@ Frame (struct hle_frame, hle.c): r0..r15 @0..60, cpsr @64, slot @68, saved hle_host_sp @72, pad @76; 80 bytes.
        .syntax unified
        .arch armv7-a
        .fpu vfpv3-d16
        .arm
        .text

        .equ HF_SP,   52
        .equ HF_LR,   56
        .equ HF_PC,   60
        .equ HF_CPSR, 64
        .equ HF_SLOT, 68
        .equ HF_HSP,  72
        .equ HF_SIZE, 80
        .equ HLE_GUESTSTACK, 1

@ 512 entries x 8 bytes: "mov ip, pc ; b hle_common".  ip = entry + 8 identifies the slot.
        .global hle_entry_table
        .align 3
hle_entry_table:
        .rept 512
        mov     ip, pc
        b       hle_common
        .endr

        .type hle_common, %function
hle_common:
        push    {r0, r1}                @ 8 bytes on the guest stack, popped again below
        ldr     r0, =hle_host_sp
        ldr     r0, [r0]
        sub     r0, r0, #HF_SIZE        @ r0 = frame on the host stack (hle_host_sp is 8-aligned)
        add     r1, r0, #8
        stmia   r1, {r2-r12}            @ r2..r12 (r12 = entry marker, not the guest ip)
        pop     {r1, r2}                @ guest r0, r1; guest sp is back to its entry value
        stmia   r0, {r1, r2}
        str     sp, [r0, #HF_SP]
        str     lr, [r0, #HF_LR]
        str     lr, [r0, #HF_PC]        @ default: return to caller
        mrs     r1, APSR
        bic     r1, r1, #0x20
        tst     lr, #1
        orrne   r1, r1, #0x20           @ caller state = Thumb if lr bit0
        str     r1, [r0, #HF_CPSR]
        ldr     r2, =hle_entry_table + 8
        sub     r2, ip, r2
        lsr     r2, r2, #3              @ slot number
        str     r2, [r0, #HF_SLOT]
        ldr     r3, =hle_host_sp
        ldr     r1, [r3]
        str     r1, [r0, #HF_HSP]
        str     r0, [r3]                @ nested frames (stub calling guest calling stub) go below
        mov     r4, r0                  @ r4 = frame across the call
        ldr     r3, =hle_depth
        ldr     r1, [r3]
        cmp     r1, #0                  @ entry from guest code (not a nested stub): keep the guest's VFP
        bne     1f                      @ registers (elfs built with VFP); host C code clobbers d0-d7
        ldr     r3, =hle_guest_vfp
        vstmia  r3!, {d0-d15}
        vmrs    r1, fpscr
        str     r1, [r3]
        ldr     r3, =hle_depth
        mov     r1, #0
1:      add     r1, r1, #1
        str     r1, [r3]
        ldr     r3, =hle_slot_count
        ldr     r1, [r3, r2, lsl #2]
        add     r1, r1, #1
        str     r1, [r3, r2, lsl #2]
        ldr     r3, =hle_slot_flags
        ldrb    r1, [r3, r2]
        ldr     r3, =hle_slot_fn
        ldr     r3, [r3, r2, lsl #2]
        tst     r1, #HLE_GUESTSTACK
        moveq   sp, r4                  @ host stack: frame bottom is the new sp (8-aligned)
        bicne   sp, sp, #7              @ guest stack: just align
        mov     r0, r4
        blx     r3                      @ fn(struct cpu_regs *)
        ldr     r3, =hle_depth
        ldr     r1, [r3]
        sub     r1, r1, #1
        str     r1, [r3]
        cmp     r1, #0                  @ back to guest code: its VFP registers (those of the thread that
        bne     2f                      @ runs now: nucleus.c swaps them on thread switches)
        ldr     r3, =hle_guest_vfp
        vldmia  r3!, {d0-d15}
        ldr     r1, [r3]
        vmsr    fpscr, r1
2:
        ldr     r1, [r4, #HF_HSP]
        ldr     r3, =hle_host_sp
        str     r1, [r3]
        b       hle_resume_r4
        .size hle_common, . - hle_common

@ restore every register from the frame at r4 and continue at frame.pc (bit0 or cpsr.T -> Thumb)
        .type hle_resume_r4, %function
hle_resume_r4:
        ldr     r2, [r4, #HF_CPSR]
        ldr     r1, [r4, #HF_PC]
        tst     r2, #0x20
        orrne   r1, r1, #1
        str     r1, [r4, #HF_PC]
        msr     APSR_nzcvq, r2
        ldmia   r4, {r0-r15}            @ sp and pc in the list: loads everything incl. interworking pc
        .size hle_resume_r4, . - hle_resume_r4

@ void hle_enter_guest(cpu_regs_t *r): host frames start at the current sp; never returns
        .global hle_enter_guest
        .type hle_enter_guest, %function
hle_enter_guest:
        mov     r4, r0
        bic     r1, sp, #7
        sub     r1, r1, #16
        ldr     r3, =hle_host_sp
        str     r1, [r3]
        b       hle_resume_r4
        .size hle_enter_guest, . - hle_enter_guest

        .ltorg
        .section .note.GNU-stack,"",%progbits
