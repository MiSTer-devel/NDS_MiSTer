#pragma once
typedef unsigned int   u32;
typedef unsigned short u16;
typedef unsigned char  u8;

// Functions of the base program, by their addresses at run time
#define pxi_send      ((int (*)(u32 tag, u32 data, u32 err))0x037FFB64)  // below 0: the queue is full
#define pxi_serve     ((void (*)(u32 tag, void (*)(u32 tag, u32 data, u32 err)))0x037FFAF4)
#define ctrdg_send    ((void (*)(u32 data))0x03808A08)
#define ctrdg_command ((void (*)(u32 tag, u32 data, u32 err))0x03808C70)

#define HEADER ((const u8 *)0x02FFE000)  // the game's
#define GAME   ((const u8 *)0x08000000)  // the game's file, where the core shows it to the ARM7
#define SAVE   ((u8 *)0x0D000000)        // the save chip's memory, 1 MiB, the same way
#define GAME_PATH ((char *)0x02FFDFC0)   // where a DSi's launcher leaves the name of the game's file

void send(u32 tag, u32 data);
void files_start(void);
void files_message(u32 data);
