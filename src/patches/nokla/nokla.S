@ NOKLA CF76: user-visible manufacturer/model (el71-native). Linked at A1ABFE00.
    .syntax unified
    .arch armv5te
    .thumb
    .text
    .global _start
_start:
@ AT+CGMI exec (table A0C3906C, was A09AE755)
    .thumb_func
cgmi_exec:
    push {r7, lr}
    ldr r7, =0xA08C1FE7     @ response begin (args r0-r3 as passed)
    blx r7
    ldr r0, =s_manuf
    ldr r7, =0xA08C1DC5     @ print line
    blx r7
    ldr r7, =0xA08C04E1     @ response end
    blx r7
    pop {r7, pc}
@ AT+CGMM exec (table A0C3907C, was A09AE7C1)
    .align 2
    .thumb_func
cgmm_exec:
    push {r7, lr}
    ldr r7, =0xA08C1FE7
    blx r7
    ldr r0, =s_model
    ldr r7, =0xA08C1DC5
    blx r7
    ldr r7, =0xA08C04E1
    blx r7
    pop {r7, pc}
@ AT+GMI / AT+FMFR? (tables A0C7AE6C, A0C7A770, was A0B06E1F)
    .align 2
    .thumb_func
gmi:
    push {r7, lr}
    ldr r0, =s_manuf
    movs r1, #6
    ldr r7, =0xA0B06E4D
    blx r7
    movs r0, #1
    pop {r7, pc}
@ ATIn (table A0C604B4, was A0A38F65): ATI9 = our own lines, everything else -> original
    .align 2
    .thumb_func
ati:
    push {r7, lr}           @ same frame as the original A0A38F64
    ldr r7, =0xA0B050C9     @ parse number (args r0-r3 as passed)
    blx r7
    cmp r0, #9
    bne 1f
    ldr r0, =s_manuf        @ the original ATI9 lines, with ours in 1 and 5
    movs r1, #0
    bl ati_line
    ldr r0, =0xA0A39290     @ "" (as the original)
    movs r1, #3
    bl ati_line
    ldr r0, =0xA0C6042F     @ "Gipsy Soft Protocolstack"
    movs r1, #3
    bl ati_line
    ldr r0, =0xA0C60358     @ "V2.550"
    movs r1, #3
    bl ati_line
    ldr r0, =s_pnp          @ was RAM "SIEMENS EL71" + spaces (30 chars)
    movs r1, #5
    bl ati_line
    movs r0, #1
    pop {r7, pc}
1:  ldr r3, =0xA0A38F6B     @ original switch with r0 = n
    bx r3
    .thumb_func
ati_line:
    ldr r3, =0xA0A39269
    bx r3                   @ tail call, returns to our caller
@ About phone -> Product (table A087606C, was A06FE61F): r0 = WS
    .align 2
    .thumb_func
product:
    ldr r1, =s_model
    ldr r3, =0xA07FF058     @ ARM, tail call
    bx r3
@ factory greeting (called from the rewritten A066CB90): r0 = WSHDR*, returns 1
    .align 2
    .thumb_func
greet:
    push {r7, lr}
    ldr r1, =s_greet
    ldr r3, =0xA09488D1     @ wsprintf (Thumb)
    blx r3
    movs r0, #1
    pop {r7, pc}
    .align 2
    .ltorg
s_manuf: .asciz "NOKLA"
s_model: .asciz "CF76"
s_greet: .asciz "NOKLA CF76"
s_pnp:   .asciz "NOKLA CF76                    "
    .align 2
