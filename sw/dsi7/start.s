@ The first instructions, and what C can't say. The program is loaded into main RAM, at a place the ARM9 soon
@ wants for itself, and moves to the ARM7's work RAM, where all of it runs:
@
@   037F8000  code, data
@   ........  stack of the main loop, down from 0380F7B0
@   0380F7B0  stack of interrupts, 2 KB
@   0380FFB0  the BIOS's: its own stack and the address of interrupt_entry
	.syntax unified
	.arm

	.macro  fn name
	.global \name
	.type   \name, %function
\name:
	.endm

	.section .text.start, "ax"
fn start
	mov     r0, #0x04000000
	str     r0, [r0, #0x208]        @ IME = 0
	msr     cpsr_c, #0x92           @ interrupts
	ldr     sp, =0x0380FFB0
	msr     cpsr_c, #0x93           @ BIOS functions
	ldr     sp, =0x0380FFDC
	msr     cpsr_c, #0x9F           @ everything else, interrupts off until the main loop
	ldr     sp, =stack_top

	adr     r0, start
	ldr     r1, =start
	ldr     r2, =image_end
1:	ldr     r3, [r0], #4
	str     r3, [r1], #4
	cmp     r1, r2
	blo     1b
	mov     r3, #0
	ldr     r1, =bss
	ldr     r2, =bss_end
	bl      clear
	ldr     r1, =main_ram
	ldr     r2, =main_ram_end
	bl      clear
	ldr     r0, =system_start
	bx      r0
clear:
	cmp     r1, r2
	strlo   r3, [r1], #4
	blo     clear
	bx      lr
	.pool

	.text
@ From the BIOS, which has saved r0 to r3, r12 and lr. If soon() was asked for, its function runs before we go back to
@ what was interrupted: on that one's stack and with interrupts on, so what another interrupt would overwrite is saved
fn interrupt_entry
	push    {lr}
	ldr     r0, =interrupts
	mov     lr, pc
	bx      r0
	cmp     r0, #0
	beq     1f
	mrs     r0, spsr
	push    {r0}
	msr     cpsr_c, #0x9F           @ as the main loop, interrupts still off
	push    {lr}
	ldr     r0, =run_soon
	mov     lr, pc
	bx      r0
	pop     {lr}
	msr     cpsr_c, #0x92           @ back in the interrupt
	pop     {r0}
	msr     spsr_cxsf, r0
1:	pop     {lr}
	bx      lr

@ The CPU's own switch: unlike IME it works at once
fn lock
	mrs     r1, cpsr
	orr     r2, r1, #0x80
	msr     cpsr_c, r2
	and     r0, r1, #0x80
	bx      lr

fn unlock
	mrs     r1, cpsr
	bic     r1, r1, #0x80
	orr     r1, r1, r0
	msr     cpsr_c, r1
	bx      lr

@ 33.5 cycles are 1 us, a round takes 4
fn wait_us
	mov     r1, r0, lsl #3
	add     r0, r1, r0, lsr #1
1:	subs    r0, r0, #1
	bhi     1b
	bx      lr

@ u32 swap(u32 v, volatile u32 *at): in one step, so the ARM9 can't come between
fn swap
	swp     r0, r0, [r1]
	bx      lr

@ Until an interrupt waits, also while they are off
fn halt
	swi     0x60000
	bx      lr

fn bios_sleep
	swi     0x70000
	bx      lr

@ void *memcpy(void *to, const void *from, size_t n). The game's file and the save are slow to reach, so it reads
@ whole words in blocks, also where the two places don't fit each other
fn memcpy
	push    {r0, r4-r10, lr}
	cmp     r2, #16
	blo     .Lbytes
1:	tst     r0, #3
	ldrbne  r3, [r1], #1
	strbne  r3, [r0], #1
	subne   r2, r2, #1
	bne     1b
	ands    r12, r1, #3
	bne     .Lshifted

	subs    r2, r2, #32
	blo     3f
2:	ldm     r1!, {r3-r10}
	stm     r0!, {r3-r10}
	subs    r2, r2, #32
	bhs     2b
3:	add     r2, r2, #32
4:	subs    r2, r2, #4
	ldrhs   r3, [r1], #4
	strhs   r3, [r0], #4
	bhs     4b
	add     r2, r2, #4

.Lbytes:
	subs    r2, r2, #1
	ldrbhs  r3, [r1], #1
	strbhs  r3, [r0], #1
	bhs     .Lbytes
	pop     {r0, r4-r10, lr}
	bx      lr

.Lshifted:                              @ each word from parts of two
	bic     r1, r1, #3
	mov     r12, r12, lsl #3
	rsb     lr, r12, #32
	ldr     r3, [r1], #4
	subs    r2, r2, #16
	blo     6f
5:	ldm     r1!, {r4-r7}
	mov     r3, r3, lsr r12
	orr     r3, r3, r4, lsl lr
	mov     r4, r4, lsr r12
	orr     r4, r4, r5, lsl lr
	mov     r5, r5, lsr r12
	orr     r5, r5, r6, lsl lr
	mov     r6, r6, lsr r12
	orr     r6, r6, r7, lsl lr
	stm     r0!, {r3-r6}
	mov     r3, r7
	subs    r2, r2, #16
	bhs     5b
6:	add     r2, r2, #16
	sub     r1, r1, #4
	add     r1, r1, r12, lsr #3
	b       .Lbytes
	.pool
