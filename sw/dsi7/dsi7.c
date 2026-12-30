// What the ARM7 program for DSi games does beyond its base. The base is Nintendo's ARM7 program for games that
// run on a DS and a DSi. It finds a DS's chips here and serves them. A DSi's other services are here:
//
//   message   service
//   20        files (files.c)
//   24        volume, filters and routes of the DSi's sound chip: taken and answered, without effect
//   18, 19, 21 to 23   only announced, which games wait for
//
// It runs in main RAM, where a DSi keeps the second part of its ARM7 programs.
#include "dsi7.h"

void enter_files(u32 tag, u32 data, u32 err);

void send(u32 tag, u32 data)
{
	while (pxi_send(tag, data, 0) < 0) ;
}

// A game says hello to the GBA slot's driver, if it was built with one, and waits for the answer. The base
// waits for that hello as well; games only a DSi runs never send it.
void ctrdg_first(u32 tag, u32 data, u32 err)
{
	if ((data & 0x3F) == 1) ctrdg_send(1);
	else ctrdg_command(tag, data, err);
}

static void sound_chip(u32 tag, u32 data, u32 err)
{
	(void)err;
	send(tag, data & 0xFF0000);  // the command back, result 0
}

static void nothing(u32 tag, u32 data, u32 err) { (void)tag; (void)data; (void)err; }

// Runs in the base's start, in place of its wait for the GBA slot's hello
void dsi7_start(void)
{
	// what a DSi's start-up code leaves for both CPUs: its switches, and where the user settings are
	*(u32 *)0x02FFFDF0 = 0x93FBFB06;
	*(u32 *)0x02FFFDF4 = 0x0000F804;
	if (!*(u32 *)0x02FFFDFC) *(u32 *)0x02FFFDFC = 0x02000400;
	*(u16 *)0x02FFFC40 = 3;  // started from internal storage, not from a card: the game reads its file through us
	files_start();
	for (u32 t = 18; t <= 23; t++) pxi_serve(t, t == 20 ? enter_files : nothing);
	pxi_serve(24, sound_chip);
}
