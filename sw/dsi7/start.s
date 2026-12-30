@ Entries from the base program, which is ARM code. A file request comes in an interrupt, whose stack is small:
@ it gets one of its own.
	.syntax unified
	.arm
	.section .text.start, "ax"
	.global enter_start, enter_files
enter_start:
	push    {r4, lr}
	ldr     r12, =dsi7_start
	mov     lr, pc
	bx      r12
	pop     {r4, lr}
	bx      lr
enter_files:
	push    {r4, lr}
	mov     r4, sp
	ldr     sp, =files_stack + 0x1000
	mov     r0, r1
	ldr     r12, =files_message
	mov     lr, pc
	bx      r12
	mov     sp, r4
	pop     {r4, lr}
	bx      lr
	.pool
	.bss
	.balign 8
files_stack:
	.space  0x1000
