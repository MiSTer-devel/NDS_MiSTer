// The sound chip of a DSi (message 24): volume, filters and routes. A DS has none, so a command is taken and answered
// without effect.
#include "system.h"

static void message(u32 data, u32 err)
{
	(void)err;
	answer(24, data & 0xFF0000, 0);  // the command again, result 0
}

void soundchip_start(void) { serve(24, message); }
