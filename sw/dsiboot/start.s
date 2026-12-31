@ The boot program (boot9.s) puts this into the ITCM and calls it when it is done with a DSi's game as with a DS's.
@ Returns r12, the header, for the start of the game; r9 and r10 stay. No stack from the DTCM's move on.
	.syntax unified
	.arm
	.section .text.start, "ax"
	.global start
start:
	mov     r7, lr
	bl      dsi_start
	mov     r12, r0
	adr     r1, cp15
	ldmia   r1!, {r0, r2-r6, r8, r11}       @ regions 0 to 7
	mcr     p15, 0, r0, c6, c0, 0
	mcr     p15, 0, r2, c6, c1, 0
	mcr     p15, 0, r3, c6, c2, 0
	mcr     p15, 0, r4, c6, c3, 0
	mcr     p15, 0, r5, c6, c4, 0
	mcr     p15, 0, r6, c6, c5, 0
	mcr     p15, 0, r8, c6, c6, 0
	mcr     p15, 0, r11, c6, c7, 0
	ldmia   r1, {r0, r2-r6, r8, r11}
	mcr     p15, 0, r0, c2, c0, 0           @ cacheable: data, code
	mcr     p15, 0, r0, c2, c0, 1
	mcr     p15, 0, r2, c3, c0, 0           @ bufferable
	mcr     p15, 0, r3, c5, c0, 2           @ access: data, code
	mcr     p15, 0, r4, c5, c0, 3
	mcr     p15, 0, r5, c9, c1, 0           @ DTCM, ITCM
	mcr     p15, 0, r6, c9, c1, 1
	mov     r0, #0                          @ the caches are empty
	mcr     p15, 0, r0, c7, c5, 0
	mcr     p15, 0, r0, c7, c6, 0
	mcr     p15, 0, r8, c1, c0, 0           @ caches and regions off: the game turns them on
	bx      r7
cp15:
	.word   0x04000033, 0x02000031, 0, 0x08000033, 0x0E00001B, 0, 0xFFFF001D, 0x02FFC01B
	.word   0x4A, 0x0A, 0x15111011, 0x05101011, 0x0E00000A, 0x20, 0x00056078, 0
