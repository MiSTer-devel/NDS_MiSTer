// The cameras (message 21). There are none, but games that use them only in passing wait for their answers: every
// command is taken and answered as done. The pictures come from the core, all black.
#include "system.h"

// A command's first word: start << 25 | parameters << 16 | command << 8 | the first parameter. Three more fit into each
// word that follows
static void message(u32 data, u32 err)
{
	static u32 command, words;  // words still to come
	if (err) return;
	if (data >> 25) {
		command = data >> 8 & 0x7F;
		words = ((data >> 16 & 0xFF) + 1) / 3;
	} else if (words) words--;
	else return;
	if (!words) answer(21, 0x2018000 | command << 8, 0);
}

void camera_start(void) { serve(21, message); }
