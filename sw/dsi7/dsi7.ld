SECTIONS {
	. = 0x02E80000;
	.text : { *(.text.start) *(.text*) *(.rodata*) }
	.data : { *(.data*) }
	.bss : { *(.bss*) *(COMMON) . = ALIGN(4); }
	program_end = .;
	/DISCARD/ : { *(.ARM*) *(.comment) }
}
