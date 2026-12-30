// The clock (message 5): a Seiko S-35180 on three pins. The ARM9 sends a command in bits 14 to 8 and gets it back
// with a result. Date and time go through seven bytes of shared memory, BCD as in the chip:
//
//   year, month, day, day of the week (0: Sunday), hour (bit 6: afternoon), minute, second
//
// Other registers use some of the same bytes, see `place`. A game can't set date and time, only two alarms.
// A transfer takes up to 0.7 ms, so all of them are done by the main loop. That also keeps them apart.
#include "system.h"

enum { OK = 0, UNKNOWN = 1, WRONG_MODE = 2, BUSY = 3 };

#define RCNT   REG16(0x04000134)
#define PINS   REG16(0x04000138)
#define SHARED 0x02FFFDE8

// ---- the chip
enum { DATA = 1, CLOCK = 2, SELECT = 4, DATA_OUT = 0x10, OUT = 0x60 };  // the last two: which pins we drive
enum { STATUS1 = 0x06, STATUS2 = 0x46, DATE = 0x26, TIME = 0x66, ALARM1 = 0x16, ALARM2 = 0x56, ADJUST = 0x36, FREE = 0x76, READ = 0x80 };

static u32 fired;  // bits 0 and 1: alarms that went off. The chip forgets them when status 1 is read, for whatever reason

// One byte in and out, bit 0 first; it changes while the clock is low
static u32 shift(u32 direction, u32 v)
{
	u32 in = 0;
	for (u32 i = 0; i < 8; i++) {
		u32 pins = OUT | SELECT | direction | (v >> i & DATA);
		PINS = pins;
		wait_us(4);
		PINS = pins | CLOCK;
		wait_us(4);
		in |= (PINS & DATA) << i;
	}
	return in;
}

static void transfer(u32 command, u8 *data, u32 n)
{
	RCNT = (RCNT & 0x3FFF) | 0x8000;
	PINS = OUT | DATA_OUT | CLOCK;
	wait_us(4);
	PINS = OUT | DATA_OUT | CLOCK | SELECT;
	wait_us(4);
	shift(DATA_OUT, command);
	for (u32 i = 0; i < n; i++)
		if (command & READ) data[i] = shift(0, 0);
		else shift(DATA_OUT, data[i]);
	PINS = OUT | DATA_OUT | CLOCK;
	if (command == (STATUS1 | READ)) fired |= data[0] >> 4 & 3;
}

static u32 get(u32 reg) { u8 v; transfer(reg | READ, &v, 1); return v; }
static void put(u32 reg, u32 v) { u8 b = v; transfer(reg, &b, 1); }

static u32 binary(u32 bcd) { return (bcd >> 4) * 10 + (bcd & 15); }

// Of year, month and day, 2000 to 2099. Counted from March, so that the leap day comes last
static u32 weekday(const u8 *date)
{
	static const u8 month[16] = {0, 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
	u32 m = binary(date[1]);
	s32 y = (s32)binary(date[0]) - (m < 3);
	return (u32)(7 + y + (y >> 2) + month[m & 15] + (s32)binary(date[2])) % 7;
}

// The hour of an alarm; its bits 7 (compare the hour) and 6 (afternoon) stay
static u32 to_24(u32 v)
{
	u32 h = v & 0x3F;
	if ((h & 15) > 9) h = 0x3F;
	else if (v & 0x40) h += (h & 15) < 8 ? 0x12 : 0x18;
	return (v & 0xC0) | (h > 0x23 ? 0 : h);
}

static void use_24_hours(void)
{
	u32 s1 = get(STATUS1), s2;
	if (s1 & 2) return;
	put(STATUS1, (s1 & 0x0C) | 2);
	s2 = get(STATUS2);
	for (u32 i = 0; i < 2; i++) {
		u32 alarm = i ? ALARM2 : ALARM1;
		u8 v[3];
		if (i ? !(s2 & 0x40) : (s2 & 0x0F) != 4) continue;  // one that is off can't be read, and is set anew anyway
		transfer(alarm | READ, v, 3);
		v[1] = to_24(v[1]);
		transfer(alarm, v, 3);
	}
}

// ---- requests
static u32 run(u32 command)
{
	// commands 10h to 19h read these, 23h to 29h write them
	static const struct { u8 reg, at, count; } place[] = {
		{DATE, 0, 7}, {DATE, 0, 4}, {TIME, 4, 3}, {ALARM1, 4, 1}, {ALARM1, 4, 3},
		{ALARM2, 4, 3}, {STATUS1, 0, 1}, {STATUS2, 2, 1}, {ADJUST, 4, 1}, {FREE, 4, 1},
	};
	u32 i = command & 15, write = command >> 4 == 2;

	if (command == 0x00) { put(STATUS1, 1); return OK; }
	if (command == 0x01) {
		if (REG8(SHARED) & 2) use_24_hours();
		return OK;
	}
	if (command < 0x10 || command > 0x29 || i > 9 || (write && i < 3)) return UNKNOWN;

	// alarm 1's register is another one, a frequency, while status 2 says so
	if (i >= 3 && i <= 5) {
		u32 s2 = get(STATUS2);
		if (i == 3 ? (s2 & 0x0B) != 1 : i == 4 ? (s2 & 0x0F) != 4 : !(s2 & 0x40)) return WRONG_MODE;
	}

	u8 v[7];
	u32 at = SHARED + place[i].at, n = place[i].count;
	if (write) for (u32 k = 0; k < n; k++) v[k] = REG8(at + k);
	transfer(place[i].reg | (write ? 0 : READ), v, n);
	if (!write) for (u32 k = 0; k < n; k++) REG8(at + k) = v[k];
	return OK;
}

static void reply(u32 command, u32 result) { answer(5, 0x8000 | command << 8 | result, 0); }

static u32 busy;

static void request(u32 command)
{
	u32 result = run(command);
	busy = 0;  // first, as the next one may come right after the answer
	reply(command, result);
}

static void message(u32 data, u32 err)
{
	u32 command = data >> 8 & 0x7F;
	if (err) return;
	if (busy || !later(request, command)) reply(command, BUSY);
	else busy = 1;
}

// ---- alarms: each goes off once, and the ARM9 is told unasked
static void alarm(u32 unused)
{
	(void)unused;
	get(STATUS1);
	u32 which = fired, s2;
	fired = 0;
	if (!which) return;
	s2 = get(STATUS2);
	if (which & 1) s2 &= ~0x0F;
	if (which & 2) s2 &= ~0x40;
	put(STATUS2, s2);
	reply(0x30, which);
}

static void chip_calls(void) { later(alarm, 0); }

void clock_start(void)
{
	u32 s1 = get(STATUS1), s2 = get(STATUS2);
	if (s1 & 0xC0 || s2 & 0x80) put(STATUS1, 1);          // it was without power, or in test mode: reset
	else if (s1 & 0x30) put(STATUS2, s2 & ~0x4F);         // an old alarm
	fired = 0;

	// date and time are there before the ARM9 asks, with the right day of the week
	u8 v[7];
	run(0x10);
	for (u32 i = 0; i < 7; i++) v[i] = REG8(SHARED + i);
	u32 day = weekday(v);
	if (v[3] != day) {
		REG8(SHARED + 3) = v[3] = day;
		transfer(DATE, v, 7);
	}
	use_24_hours();

	RCNT = 0x8100;  // the chip's pin may interrupt
	on_interrupt(7, chip_calls);
	serve(5, message);
}
