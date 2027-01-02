@ Action Replay DS codes, run by the ARM7 once a frame, as GBATEK describes them ("DS Cart Cheat Action Replay DS",
@ version 1.54). At each VBlank with a list there, nds_ss raises the ARM7's FIQ and sw/savestate/entry7.s jumps here.
@
@ The ARM7's 4 KiB at 0x0000A000 (nds_wram 0x1D000). Only this program writes there, and nds_cheats:
@   0x000  this program
@   0x7F0  its stack, down
@   0x7F4  codes in the list      from nds_cheats
@   0x7F8  frames the game has run, up to RUNS; 0 at each start, from nds_cheats
@   0x7FC  C5's counter
@   0x800  the list: 256 codes of two words
@
@ r0 a code's first word, r1 its second; r2 r3 lr free
@ r4 the loop's rounds left, r5 its first code (0: none), r6 its conditions
@ r7 LIST, r8 the next code, r9 the list's end; r10 offset, r11 data
@ r12 the conditions, the innermost in bit 0: 1 false. Codes run while all are true (0)
        .syntax unified
        .arm
        .text
        .equ    LIST, 0x0000A800
        .equ    RUNS, 8
        .equ    CTL, 0x04000F1C         @ nds_ss
        .equ    SLEEPS, 1 << 18
        .equ    ON, 1 << 22             @ a list is there, and whole
        .equ    TAKEN, 1 << 4           @ in the top byte

        .global cheat
cheat:                                  @ (a FIQ has its own r8 to r14)
        ldr     r8, =CTL
        ldr     r9, [r8]
        tst     r9, #SLEEPS
        bne     asleep
        tst     r9, #ON
        beq     taken
        ldr     sp, =LIST - 16
        push    {r0-r7, lr}
        ldr     r7, =LIST
        ldmdb   r7, {r0, r1, r2}
        cmp     r1, #RUNS
        blo     wait
        mov     r8, r7
        add     r9, r7, r0, lsl #3
        mov     r5, #0
        mov     r10, #0
        mov     r11, #0
        mov     r12, #0

loop:   cmp     r8, r9
        bhs     done
        ldmia   r8!, {r0, r1}
        mov     r2, r0, lsr #28
        cmp     r12, #0                 @ stands in the table: eq means all true
        add     pc, pc, r2, lsl #5      @ 8 instructions each
        nop
tab:                                    @ 0: a word
        bne     loop
        add     r3, r0, r10
        bic     r3, r3, #3
        tst     r3, #0xFB000000
        bleq    guard
        str     r1, [r3]
        b       loop
        .org    tab + 0x20
        bne     loop                    @ 1: a halfword
        add     r3, r0, r10
        sub     r3, r3, #0x10000000
        bic     r3, r3, #1
        tst     r3, #0xFB000000
        bleq    guard
        strh    r1, [r3]
        b       loop
        .org    tab + 0x40
        bne     loop                    @ 2: a byte
        add     r3, r0, r10
        sub     r3, r3, #0x20000000
        tst     r3, #0xFB000000
        bleq    guard
        strb    r1, [r3]
        b       loop
        .org    tab + 0x60
        beq     word                    @ 3 to 6: the second word is >, <, =, <> the word at the address
        b       false
        .org    tab + 0x80
        beq     word
        b       false
        .org    tab + 0xA0
        beq     word
        b       false
        .org    tab + 0xC0
        beq     word
        b       false
        .org    tab + 0xE0
        beq     half                    @ 7 to A: the same with a halfword and a mask
        b       false
        .org    tab + 0x100
        beq     half
        b       false
        .org    tab + 0x120
        beq     half
        b       false
        .org    tab + 0x140
        beq     half
        b       false
        .org    tab + 0x160
        addeq   r3, r0, r10             @ B: offset = the word at the address + offset
        subeq   r3, r3, #0xB0000000
        biceq   r3, r3, #3
        ldreq   r10, [r3]
        b       loop
        .org    tab + 0x180
        and     r2, r0, #0x0F000000     @ C
        cmp     r2, #0x05000000
        beq     c5
        b       ccode
        .org    tab + 0x1A0
        and     r2, r0, #0x0F000000     @ D
        adr     r3, dtab
        add     pc, r3, r2, lsr #19     @ (r12's comparison still stands)
        .org    tab + 0x1C0
        b       ecode                   @ E
        .org    tab + 0x1E0
        bne     loop                    @ F: copies from the offset to the address
        bic     r2, r0, #0xF0000000
        mov     r3, r10
        b       copy
        .org    tab + 0x200
dtab:   mov     r12, r12, lsr #1        @ D0: end of the last condition
        b       loop
        .org    tab + 0x220
        b       next                    @ D1: next round
        .org    tab + 0x240
        b       next                    @ D2: next round, or end of all
        .org    tab + 0x260
        moveq   r10, r1                 @ D3: offset
        b       loop
        .org    tab + 0x280
        addeq   r11, r11, r1            @ D4: data +
        b       loop
        .org    tab + 0x2A0
        moveq   r11, r1                 @ D5: data
        b       loop
        .org    tab + 0x2C0
        bne     loop                    @ D6: data to a word, offset + 4
        add     r3, r1, r10
        bic     r3, r3, #3
        tst     r3, #0xFB000000
        bleq    guard
        str     r11, [r3]
        add     r10, r10, #4
        b       loop
        .org    tab + 0x2E0
        bne     loop                    @ D7: a halfword, offset + 2
        add     r3, r1, r10
        bic     r3, r3, #1
        tst     r3, #0xFB000000
        bleq    guard
        strh    r11, [r3]
        add     r10, r10, #2
        b       loop
        .org    tab + 0x300
        bne     loop                    @ D8: a byte, offset + 1
        add     r3, r1, r10
        tst     r3, #0xFB000000
        bleq    guard
        strb    r11, [r3]
        add     r10, r10, #1
        b       loop
        .org    tab + 0x320
        addeq   r3, r1, r10             @ D9: data from a word
        biceq   r3, r3, #3
        ldreq   r11, [r3]
        b       loop
        .org    tab + 0x340
        addeq   r3, r1, r10             @ DA: a halfword
        biceq   r3, r3, #1
        ldrheq  r11, [r3]
        b       loop
        .org    tab + 0x360
        addeq   r3, r1, r10             @ DB: a byte
        ldrbeq  r11, [r3]
        b       loop
        .org    tab + 0x380
        addeq   r10, r10, r1            @ DC: offset +
        b       loop
        .org    tab + 0x3A0
        b       loop                    @ DD to DF: none
        .org    tab + 0x3C0
        b       loop
        .org    tab + 0x3E0
        b       loop

@ Address 0 means the offset
half:   bics    r3, r0, r2, lsl #28
        moveq   r3, r10
        bic     r3, r3, #1
        ldrh    r3, [r3]
        bic     r3, r3, r1, lsr #16
        mov     r1, r1, lsl #16
        mov     r1, r1, lsr #16
        sub     r2, r2, #4
        b       1f
word:   bics    r3, r0, r2, lsl #28
        moveq   r3, r10
        bic     r3, r3, #3
        ldr     r3, [r3]
1:      sub     r2, r2, #3
        cmp     r1, r3
        add     pc, pc, r2, lsl #3
        nop
        movls   r12, #1                 @ 3, 7: not greater
        b       loop
        movhs   r12, #1                 @ 4, 8: not less
        b       loop
        movne   r12, #1                 @ 5, 9: not equal
        b       loop
        moveq   r12, #1                 @ 6, A: equal
        b       loop
false:  mov     r12, r12, lsl #1        @ a condition inside a false one: false
        orr     r12, r12, #1
        b       loop

c5:     ldr     r3, [r7, #-4]           @ C5: the counter + 1; true if its masked bits are the upper half
        add     r3, r3, #1
        str     r3, [r7, #-4]
        cmp     r12, #0
        bne     false
        and     r3, r3, r1
        mov     r3, r3, lsl #16
        mov     r3, r3, lsr #16
        cmp     r3, r1, lsr #16
        movne   r12, #1
        b       loop
ccode:  cmp     r2, #0x01000000         @ C1, C2 of other cheat programs: machine code follows, which is no code here
        cmpne   r2, #0x02000000
        beq     done
        cmp     r12, #0
        bne     loop
        cmp     r2, #0                  @ C0: a loop starts
        moveq   r4, r1
        moveq   r5, r8
        moveq   r6, r12
        cmp     r2, #0x04000000         @ C4: offset = this code's address
        subeq   r10, r8, #8
        cmp     r2, #0x06000000         @ C6: the offset to an address
        bne     loop
        bic     r3, r1, #3
        tst     r3, #0xFB000000
        bleq    guard
        str     r10, [r3]
        b       loop

next:   cmp     r5, #0
        beq     1f
        mov     r12, r6
        subs    r4, r4, #1
        movhs   r8, r5
        bhs     loop
        mov     r5, #0
1:      cmp     r2, #0x02000000
        moveq   r10, #0
        moveq   r11, #0
        moveq   r12, #0
        b       loop

@ A store to 0x00xxxxxx or 0x04xxxxxx, r3. On a DS the ARM7's BIOS takes none; here this program and the save states' lie
@ behind it, and a pointer the game has not set yet leads there. Of these only the list itself can be written (C4). Nor
@ can the core's own registers, 0x04000F00-FFF. The rest goes to address 0, where nothing is written
guard:  movs    r2, r3, lsr #24
        bne     1f
        cmp     r3, r9
        movhs   r3, #0
        cmp     r3, r7
        movlo   r3, #0
        bx      lr
1:      bic     r2, r3, #0x04000000
        mov     r2, r2, lsr #8
        cmp     r2, #0xF
        moveq   r3, #0
        bx      lr

ecode:  sub     r3, r9, r8              @ E: the list's own bytes, not past its end, to the address + offset
        cmp     r1, r3
        movhi   r1, r3
        mov     r3, r8
        add     r2, r1, #7
        bic     r2, r2, #7
        add     r8, r8, r2
        cmp     r12, #0
        bne     loop
        bic     r2, r0, #0xF0000000
        add     r2, r2, r10
copy:   adds    r0, r2, r1              @ r1 bytes from r3 to r2, to r0; the same places are closed to it
        bhs     loop
        mov     lr, #0x04000000
        add     lr, lr, #0x1000
        cmp     r2, lr
        bhs     1f
        sub     lr, lr, #0x100
        cmp     r0, lr
        bhi     loop
        movs    lr, r2, lsr #24
        bne     1f
        cmp     r2, r7
        blo     loop
        cmp     r0, r9
        bhi     loop
1:      orr     r0, r2, r3              @ words while both are aligned
        tst     r0, #3
        bne     3f
2:      subs    r1, r1, #4
        ldrhs   r0, [r3], #4
        strhs   r0, [r2], #4
        bhi     2b
        beq     loop
        add     r1, r1, #4
3:      subs    r1, r1, #1
        ldrbhs  r0, [r3], #1
        strbhs  r0, [r2], #1
        bhi     3b
        b       loop

@ Codes start RUNS frames after the game's ARM7 has its VBlank interrupt on, which an Action Replay hooks. Earlier the
@ ARM9's program may still be packed. The DS's menu has that interrupt too; as it starts the card, the firmware sets its
@ boot messages to 7 and 6 (GBATEK, "BIOS RAM Usage")
wait:   mov     r3, #0x04000000
        ldr     r2, [r3, #0x208]        @ IME
        ldr     r0, [r3, #0x210]        @ IE
        and     r2, r2, r0
        tst     r2, #1
        beq     done
        ldr     r2, [r3, #0xF18]        @ bit 1: started with the DS's menu
        tst     r2, #2
        beq     1f
        ldr     r3, =0x027FF880
        ldmia   r3, {r2, r3}
        cmp     r2, #7
        cmpeq   r3, #6
        bne     done
1:      add     r1, r1, #1
        str     r1, [r7, #-8]

done:   pop     {r0-r7, lr}
        ldr     r8, =CTL
taken:  mov     r9, #TAKEN
        strb    r9, [r8, #3]
        ldr     r9, [r8]                @ (the write is through before the next FIQ can come)
        subs    pc, lr, #4

@ The DS fell asleep as the FIQ came: back to sleep, until an interrupt or a save state's FIQ
asleep: mov     r9, #TAKEN
        strb    r9, [r8, #3]
        ldr     r9, [r8]
        mov     r10, #0x04000000
        mov     r9, #0xC0
        strb    r9, [r10, #0x301]
        nop
        nop
        ldr     r9, [r8]
        tst     r9, #0x280000
        movne   pc, #0xE000             @ (sw/savestate/entry7.s, lr as the FIQ left it)
        subs    pc, lr, #4
        .ltorg
