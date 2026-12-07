/* bt-pan-fw session image at IMG_BASE (--defsym): XIP = in flash right after the flash part;
   _RAM variant = 0, with --emit-relocs (main.c img_load adds the heap address to the ABS32 words). */
ENTRY(img_hdr)
SECTIONS
{
	. = IMG_BASE;
	.text : {
		KEEP(*(.img_hdr))
		*(.text*) *(.glue_7*) *(.vfp11_veneer) *(.v4_bx)
		*(.rodata*)
		. = ALIGN(4);
	}
	.data : { *(.data*) }
	.bss : { *(.bss*) *(COMMON) }
	ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "the session image must not have static RAM")
	/DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) *(.comment) }
}
