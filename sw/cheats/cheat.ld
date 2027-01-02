SECTIONS
{
    . = 0x0000A000;
    .text : { *(.text*) }
    ASSERT(SIZEOF(.text) <= 0x7C0, "the program reaches its stack")
    /DISCARD/ : { *(.ARM.attributes) *(.comment) *(.ARM.exidx*) }
}
