/* Boot ROM: position independent, linked at 0. */
SECTIONS
{
    . = 0;
    .text : { *(.text.vectors) *(.text*) *(.rodata*) }
    /DISCARD/ : { *(.ARM.attributes) *(.comment) *(.ARM.exidx*) }
}
