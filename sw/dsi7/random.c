// Random numbers for a game's encryption (message 19). On a DSi its AES chip makes them; here a plain generator, as
// nothing depends on their quality.
//
// A request: a word with start << 25 | command << 21, then its bytes, three a word, the first one on top. The answer is one
// word, start << 25 | 7 << 21 | 1, or 0 if it failed. Commands: 1 twenty bytes of seed, 2 the address (four bytes) that gets sixteen random bytes
#include "system.h"

static void message(u32 data, u32 err)
{
	static u32 command, got, address, state = 0x2545F491;
	if (err) return;
	if (data >> 25) {
		command = data >> 21 & 15;
		got = address = 0;
	} else for (int s = 16; s >= 0; s -= 8, got++) {
		u32 byte = data >> s & 0xFF;
		if (command == 1 && got < 20) state = (state ^ byte) * 0x01000193;
		if (command == 2 && got < 4) address |= byte << 8 * got;
	}
	if (got < (command == 1 ? 20u : command == 2 ? 4u : 0u)) return;
	if (command == 2 && address >= 0x02000000 && address <= 0x03000000 - 16) for (u32 i = 0; i < 16; i++) {
		if (!state) state = 1;
		state ^= state << 13; state ^= state >> 17; state ^= state << 5;
		REG8(address + i) = state >> 11;
	}
	answer(19, 0x2000000 | 7 << 21 | (command == 1 || command == 2), 0);
}

void random_start(void) { serve(19, message); }
