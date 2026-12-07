/* ram_sync(from, to): clean the D-cache lines of [from, to), drain the write buffer, invalidate the
 * I-cache, so the image copied to the heap can run. CP15 needs a privileged mode: from USR, "svc 4"
 * (EL71 SWI handler at 0x278, case 4 at 0x34C: SPSR mode bits |= 0x1F) returns in SYS, as ElfLoader's
 * ExecuteIMB does; IRQs off; then the caller's CPSR (mode + IRQ bits) back. No stack use. */
	.syntax unified
	.section .text.ram_sync,"ax",%progbits
	.arm
	.global ram_sync
	.type ram_sync, %function
ram_sync:
#ifdef HOSTNET
	bx	lr	/* el71-native: no privileged code (mrs/msr/svc/mcr would trap); native caches are coherent */
#endif
	mrs	r3, cpsr
	and	r2, r3, #31
	cmp	r2, #16
	svceq	4
	mrs	r2, cpsr
	orr	r2, r2, #0xC0
	msr	cpsr_c, r2
	bic	r0, r0, #31
1:	mcr	p15, 0, r0, c7, c10, 1
	add	r0, r0, #32
	cmp	r0, r1
	bcc	1b
	mov	r0, #0
	mcr	p15, 0, r0, c7, c10, 4
	mcr	p15, 0, r0, c7, c5, 0
	msr	cpsr_c, r3
	bx	lr
	.size ram_sync, . - ram_sync
