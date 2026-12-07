/* bt-pan-fw flash part at CODE_BASE (FW_CODE_BASE, --defsym): Thumb, no RAM. The session image follows
   it (tools/mkvkp.py), all within CODE_BASE..+0xFFFF (CODE_BASE + 0x10000 = menuext). */
ENTRY(idle_msg)
SECTIONS
{
	. = CODE_BASE;
	.text : {
		KEEP(*(.text.idle_msg))
		KEEP(*(.text.pan_lman_up)) KEEP(*(.text.pan_lman_down)) KEEP(*(.text.app_subproc)) /* the image calls them (tools/syms.py) */
		*(.text*) *(.glue_7*) *(.vfp11_veneer) *(.v4_bx)
		KEEP(*(.rodata.img_desc)) KEEP(*(.rodata.bt_pan_sizes))
		*(.rodata*)
		. = ALIGN(4);
	}
	.data : { *(.data*) }
	.bss : { *(.bss*) *(COMMON) }
	ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "the flash part must not have static RAM")
	/DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) *(.comment) }
}
