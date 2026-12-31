SECTIONS {
	. = 0x037F8000;
	.text : { *(.text.start) *(.text*) *(.rodata*) }
	.data : { *(.data*) . = ALIGN(8); }
	image_end = .;
	.main_ram 0x02F80000 (NOLOAD) : { main_ram = .; . += 8; /* STATE_BUSY, STATE_LOADED */ *(.bss.main_ram) . = ALIGN(4); main_ram_end = .; }
	.bss image_end (NOLOAD) : { bss = .; *(.bss*) *(COMMON) . = ALIGN(4); bss_end = .; }
	stack_top = 0x0380F7B0;
	ASSERT(stack_top - bss_end >= 0x1400, "the ARM7's work RAM is full")
	ASSERT(main_ram_end <= 0x02FE0000, "main RAM is full")
	/DISCARD/ : { *(.ARM*) *(.comment) }
}
