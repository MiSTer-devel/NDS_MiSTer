#pragma once
// What the services of our ARM7 program get from its system part (system.c). There are no threads: interrupts, and
// a main loop that does the work they put off. Interrupts don't interrupt each other; their stack is 2 KB.
typedef unsigned int       u32;
typedef unsigned short     u16;
typedef unsigned char      u8;
typedef unsigned long long u64;
typedef int                s32;
typedef short              s16;
typedef signed char        s8;

#define REG32(a) (*(volatile u32 *)(a))
#define REG16(a) (*(volatile u16 *)(a))
#define REG8(a)  (*(volatile u8 *)(a))

// ---- messages from and to the ARM9 (IPC FIFO). data: the upper 26 bits; err: bit 5
void serve(u32 type, void (*message)(u32 data, u32 err));  // and announce the type. Called in the interrupt, word by word
void answer(u32 type, u32 data, u32 err);                  // from anywhere, never waits: a queue feeds the FIFO, in order
int  tell(u32 type, u32 data, u32 err);                    // the same for what the ARM9 didn't ask for. It must not take
                                                           // the answers' room: 0 if there is no other, try again later
void send_answers(void);                                   // waits until all are in the FIFO, also with interrupts off

// ---- interrupts
u32  lock(void);        // interrupts off; returns what unlock() needs. May be nested
void unlock(u32 old);
void on_interrupt(u32 bit, void (*f)(void));  // one per bit of IE; enables it. 0: off. Bits 0 VBlank, 2 VCount,
                                              // 3 timer 0, 17 and 18 FIFO belong to the system
void on_vblank(void (*f)(void));              // up to 8, in the order they were added
void on_line(u32 slot, u32 line, void (*f)(void));  // at that line of every frame; slots 0 to 7; f 0: off

// ---- work outside interrupts
int  later(void (*f)(u32), u32 arg);  // the main loop calls it, in order, with interrupts on; 0: the queue (32) is full
void soon(void (*f)(void));           // for sound only, there is room for one: f runs, with interrupts on, as soon as none
                                      // is being served, and the main loop's work waits. Asked for again while it runs,
                                      // it runs once more. It must not take the slot, which that work may hold
u64  now(void);                       // 33.513982 MHz / 64, since the start
void wait_us(u32 us);                 // busy

// ---- sleep and sound
void bios_sleep(void);                 // SWI 7: the console stands still until an interrupt that IE allows
void bios_bias(u32 level, u32 delay);  // what SWI 8 does: moves the sound's zero line to 0 or (level 1) 200h, step by
                                       // step with 4 * delay cycles in between

// ---- memory
#define MAIN_RAM __attribute__((section(".bss.main_ram")))  // for large variables: 384 KB, zero at the start. The ARM9
                                                            // can read them there, uncached
void take_slot(void);  // the GBA slot, where the game's file and the save are: hold it while you use them. Waits;
void give_slot(void);  // not for interrupts

// ---- save states. The core's program for them comes in between any two instructions. It replaces all RAM, but not the
// save memory. So it waits while BUSY isn't 0, and sets LOADED to 1 after a load. Their place is fixed (dsi7.ld)
#define STATE_BUSY   REG32(0x02F80000)
#define STATE_LOADED REG32(0x02F80004)

// ---- what a service has to offer: its start, called once with interrupts off, before the ARM9 is let go
void clock_start(void);     // 5
void spi_start(void);       // 4, 6, 8, 9: they share the bus
void sound_start(void);     // 7
void files_start(void);     // 20
void random_start(void);    // 19
void camera_start(void);    // 21
void soundchip_start(void); // 24
