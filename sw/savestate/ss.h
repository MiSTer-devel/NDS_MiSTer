// The save states' program: what its two halves share.
// The window (16 KiB of the external SRAM): the ARM9 at 0xFFFF4000, the ARM7 at 0xC000.
//   0x0000 ARM9 code   0x2000 ARM7 code   0x2800 the ARM7's registers as last written (restore)
//   0x2E00 struct ss
//   0x3400 ARM9 stack  0x3C00 ARM7 stack
typedef unsigned char u8; typedef unsigned short u16; typedef unsigned int u32; typedef u32 uptr;
typedef volatile u8 vu8; typedef volatile u16 vu16; typedef volatile u32 vu32;
#define R8(a)  (*(vu8*)(a))
#define R16(a) (*(vu16*)(a))
#define R32(a) (*(vu32*)(a))
#define IO 0x04000000u
// With -DDSI: the program for DSi games, with their memories and without a card. Our ARM7 program (sw/dsi7) keeps two
// words here: not 0 while it is at the game's save or the firmware; and 1 from us once a state is loaded, as its
// view of the save's file system may then be an old one
#define DSI7_BUSY   0x02F80000u
#define DSI7_LOADED 0x02F80004u
// nds_ss's control register
#define CTL (IO + 0xF1C)
#define C_RUN 1u
#define C_DONE 2u
#define C_ERR 4u
#define C_MODE 8u
// (the status reads in bits 20:16: bits 7:0 of the word are the host's save information, the boot ROM's)
#define S_SAVE (1u << 16)
#define S_LOAD (2u << 16)
#define S_SLEEP (4u << 16)
#define S_TRAP (8u << 16)
#define S_RUN (16u << 16)

// a timer's IF flag: from 0xFFFF at F/1 with its IRQ on it overflows on the next 33 MHz tick; then off again
#ifdef RAISE_MUT
#define RAISE(a) (void)(a)
#else
#define RAISE(a) do { R32(a) = 0x00C0FFFF; (void)R16(a); R16((a) + 2) = 0; } while (0)
#endif

// (a load) IF as it was at the save. While this program runs the core takes an IF write as the new value
// (sys_irq put). If the 1s written first do not read back, writes only clear as ever: then only the timers'
// flags come back, through RAISE (the DMA and VBlank flags nothing raises by itself with the DMAs off).
// Returns the flags still to raise, timer 0 at bit 0
static inline u32 if_back(u32 v)
{
    R32(IO + 0x214) = ~0u;
    if (~R32(IO + 0x214) & 0xF01) return v >> 3;
    R32(IO + 0x214) = v;
    return 0;
}

// a CPU's registers, as entry9.s / entry7.s store them
struct regs { u32 r0_7[8], usr8_14[7], irq[3], svc[3], abt[3], und[3], pc, cpsr, ctl; };   // 30 words
struct cpu { u16 tmr[4]; u32 dma[4]; u32 rxn, rx[16]; };

#ifndef DSI
enum { BUF = 0x400000 };            // the state's buffer
#else
enum { BUF = 0x5FF800 };            // (a slot is 6 MiB, with 8 bytes before)
#endif

struct ss
{
    // the state's own part: saved, and loaded as a whole
    struct regs r9, r7;             // (the assembler knows r9 at +0, r7 at +120)
    u32 slept;                      // +240: the ARM7 was in HALTCNT's sleep: it goes back to it
    struct cpu c9, c7;
    u32 cp15[15];                   // c2,0 c2,1 c3 c5,2 c5,3 c6,0-7 c9,0 c9,1
    u32 snd[16];                    // SOUNDxCNT as read
    u32 gxstat, capcnt;
    u32 pm0;                        // the power manager's control register (amplifier, backlights)
    u32 if9, if7;                   // IF: the IRQs pending and not taken yet (a state of version 1 has none)
    u32 state_end;
    // the two programs' meeting
    vu32 in7, go, at7, at9, quiet7, count;
    // the last load's record. No load overwrites it and every save takes it along (this struct up to
    // state_end is loaded, the rest is not), so the next state made shows where a failed load ended
    // 0 none since the start; 1 waits for the card; 2 the header; 3 unpacks; 4 loaded; 5 a damaged block
    vu32 step;
    vu32 frames;                    // looks at the card so far
    vu32 rom7, aux7;          // the ARM7's ROMCTRL, and AUXSPICNT with EXMEMSTAT above it, at the last look
    u32 h[6];                       // the header as the DS read it
    vu32 game;                      // the running game's code
    vu32 x[(BUF + 0x7FFFF) >> 19];  // the checksum after each 512 KiB of the buffer
};
enum { GO_NONE, GO_SAVE, GO_LOAD };
