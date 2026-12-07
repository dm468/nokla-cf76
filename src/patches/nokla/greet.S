@ Replacement of the greeting getter A066CB90 (WSHDR *ws) in place: same logic as the original
@ (OwnGreeting.Text, then OwnGreeting.ConsortiumN, then the factory text), but the factory text is
@ "NOKLA CF76" (nokla_greet, A1ABFE..) instead of the config value "BenQ-Siemens EL71". Size <= 0x78.
    .syntax unified
    .arch armv5te
    .thumb
    .text
    .equ op_get, 0xA06C4298      @ consortium index (r0 = 4)
    .equ cfg_get, 0xA05ADF5A     @ (ws, 6, section, key) -> found
    .equ ws_len, 0xA05003FA
    .global _start
    .thumb_func
_start:
    push {r4, r5, r6, lr}
    adds r5, r0, #0
    movs r0, #4
    bl op_get
    adds r6, r0, #0
    movs r1, #6
    adds r0, r5, #0
    ldr r3, =0xA066CEDC         @ "Text"
    ldr r2, =0xA066CED0         @ "OwnGreeting"
    bl cfg_get
    adds r4, r0, #0
    cmp r6, #0
    blt check
    cmp r4, #0
    beq cons
    adds r0, r5, #0
    bl ws_len
    cmp r0, #0
    bne done
cons:
    lsls r0, r6, #2
    ldr r1, =0xA0853814         @ "Consortium1".."Consortium10"
    ldr r3, [r1, r0]
    movs r1, #6
    adds r0, r5, #0
    ldr r2, =0xA066CED0
    bl cfg_get
    adds r4, r0, #0
check:
    cmp r4, #0
    beq fact
    adds r0, r5, #0
    bl ws_len
    cmp r0, #0
    bne done
fact:
    adds r0, r5, #0
    ldr r3, =NOKLA_GREET
    blx r3
    adds r4, r0, #0
done:
    adds r0, r4, #0
    pop {r4, r5, r6, pc}
    .align 2
    .ltorg
end:
