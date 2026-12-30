// The services on the SPI bus: settings in the firmware flash (message 4), touch screen (6), power (8) and
// microphone (9). A request is one or more words of 26 bits:
//
//   bit 25       first word: forgets the parameters of the request before
//   bit 24       last word: the request is complete
//   bits 19-16   which of 16 parameters
//   bits 15-0    its value
//
// Parameter 0 is the command, and a small argument in bits 7-0. The answer is one word: 3000000h, the command + 80h
// in bits 15-8, a result in bits 7-0. Parameters are checked when a request comes, memory is read when it runs.
//
// The bus does one thing at a time, so all four share one waiting line, which the main loop works off. Automatic
// touch samples, the end of a recording and changes of the power LED queue up there too. Only the microphone's timer
// uses the bus in an interrupt, and only while the line is empty.
#include <string.h>
#include "system.h"

enum { SETTINGS = 4, TOUCH = 6, POWER = 8, MICROPHONE = 9 };
enum { OK = 0, UNKNOWN = 1, BAD = 2, NOT_NOW = 3, NO_ROOM = 4 };
enum { OFF, STARTING, ON, STOPPING };  // automatic touch samples, and a recording

#define DISPLAY_LINE REG16(0x04000006)
#define TIMER3       REG32(0x0400010C)
#define KEYCNT       REG16(0x04000132)
#define RCNT         REG16(0x04000134)
#define EXTKEYIN     REG16(0x04000136)
#define SPICNT       REG16(0x040001C0)
#define SPIDATA      REG16(0x040001C2)
#define IE           REG32(0x04000210)
#define IF           REG32(0x04000214)
#define POWCNT2      REG16(0x04000304)
#define SOUNDCNT     REG16(0x04000500)

// ---- the bus
enum { POWER_CHIP = 0x8002, FLASH = 0x8100, TOUCH_CHIP = 0x8201 };  // SPICNT; at 1, 4 and 2 MHz

// One byte out, one in. more: the chip stays selected
static u32 spi(u32 chip, u32 v, u32 more)
{
	SPICNT = chip | (more ? 0x800 : 0);
	SPIDATA = v;
	while (SPICNT & 0x80) ;
	return SPIDATA;
}

// The touch screen's chip also has the microphone. Its answer is in bits 14-3
static u32 convert(u32 command)
{
	spi(TOUCH_CHIP, command, 1);
	u32 high = spi(TOUCH_CHIP, 0, 1);
	return high << 8 | spi(TOUCH_CHIP, 0, 0);
}

// ---- the waiting line
typedef void job(const u16 *p);  // p: the 16 parameters

static struct { job *run; u16 p[16]; } line[16];
static u32 line_first, line_length;
static volatile u32 bus_in_use;  // from when a job is queued until the line is empty and the last one is done

static void next_job(u32 unused)
{
	(void)unused;
	for (;;) {
		u16 p[16];
		u32 old = lock(), more;
		job *run = line[line_first].run;
		memcpy(p, line[line_first].p, sizeof p);
		line_first = (line_first + 1) & 15;
		line_length--;
		unlock(old);

		run(p);

		old = lock();
		more = line_length;
		if (!more) bus_in_use = 0;
		unlock(old);
		if (!more || later(next_job, 0)) return;  // other services get their turn in between
	}
}

static int queue(job *run, const u16 *p)  // 0: no room
{
	u32 old = lock();
	int room = line_length < 16 && (bus_in_use || later(next_job, 0));
	if (room) {
		u32 i = (line_first + line_length++) & 15;
		line[i].run = run;
		memcpy(line[i].p, p, sizeof line[i].p);
		bus_in_use = 1;
	}
	unlock(old);
	return room;
}

static const u16 nothing[16] = {0};

// ---- requests and answers
static int complete(u16 *p, u32 data)
{
	if (data >> 25 & 1) memset(p, 0, 32);
	p[data >> 16 & 15] = data;
	return data >> 24 & 1;
}

#define ANSWER(command, result) (0x3000000 | ((command) | 0x80) << 8 | (result))
#define LONG(i) ((u32)p[i] << 16 | p[(i) + 1])

// The command says which service answers, even when it was sent to the wrong one
static void reply(u32 command, u32 result)
{
	static const u8 service[4] = {TOUCH, SETTINGS, MICROPHONE, POWER};
	answer(service[command >> 5 & 3], ANSWER(command, result), 0);
}

static int in_turn(job *run, const u16 *p)
{
	int room = queue(run, p);
	if (!room) reply(p[0] >> 8, NO_ROOM);
	return room;
}

// ---- settings: the firmware flash
static u32 flash_status(void)  // bit 0: busy, bit 1: may be written
{
	spi(FLASH, 0x05, 1);
	return spi(FLASH, 0, 0);
}

static void flash_at(u32 command, u32 at, u32 more)
{
	spi(FLASH, command, 1);
	spi(FLASH, at >> 16 & 0xFF, 1);
	spi(FLASH, at >> 8 & 0xFF, 1);
	spi(FLASH, at & 0xFF, more);
}

static u32 flash_ram(const u16 *p)  // where in RAM the data goes or comes from
{
	switch (p[0] >> 8) {
	case 0x22: case 0x2C: return (u32)p[0] << 24 | p[1] << 8 | p[2] >> 8;
	case 0x23: case 0x24: return LONG(4);
	case 0x25: case 0x26: return LONG(3);
	default: return 0x02000000;  // not needed
	}
}

static u32 flash_run(const u16 *p)
{
	// the chip's commands for 20h to 2Dh
	static const u8 chip[14] = {0x06, 0x04, 0x05, 0x03, 0x0B, 0x0A, 0x02, 0xDB, 0xD8, 0xB9, 0xAB, 0xC7, 0x9F, 0xFF};
	u32 c = p[0] >> 8, at = (p[0] & 0xFF) << 16 | p[1], ram = flash_ram(p), n;

	if (c < 0x20 || c > 0x2D) return UNKNOWN;
	if ((c == 0x23 || c == 0x24) && flash_status() & 1) return NOT_NOW;
	if (((c >= 0x25 && c <= 0x28) || c == 0x2B) && (flash_status() & 3) != 2) return NOT_NOW;

	switch (c) {
	case 0x22:
		REG8(ram) = flash_status();
		break;
	case 0x23: case 0x24:
		n = LONG(2);
		if (!n) break;
		flash_at(chip[c - 0x20], at, 1);
		if (c == 0x24) spi(FLASH, 0, 1);
		while (n--) REG8(ram++) = spi(FLASH, 0, n);
		break;
	case 0x25: case 0x26:
		n = 0x100 - (at & 0xFF);  // up to the page's end; the chip would go on at its start
		if (n > p[2]) n = p[2];
		if (!n) break;
		flash_at(chip[c - 0x20], at, 1);
		while (n--) spi(FLASH, REG8(ram++), n);
		break;
	case 0x27: case 0x28:
		flash_at(chip[c - 0x20], at, 0);
		break;
	case 0x2C:
		spi(FLASH, chip[c - 0x20], 1);
		REG8(ram) = spi(FLASH, 0, 1);
		REG8(ram + 1) = spi(FLASH, 0, 0);
		break;
	default:
		spi(FLASH, chip[c - 0x20], 0);
	}
	return OK;
}

static void flash_job(const u16 *p) { u32 result = flash_run(p); reply(p[0] >> 8, result); }

static void settings_message(u32 data, u32 err)
{
	static u16 p[16];
	if (err || !complete(p, data)) return;
	if (flash_ram(p) >> 24 != 2) reply(p[0] >> 8, BAD);
	else in_turn(flash_job, p);
}

// ---- the user settings, which both CPUs expect in RAM from the start
static u32 half(const u8 *p) { return p[0] | p[1] << 8; }

static void flash_read(u32 at, u8 *to, u32 n)
{
	flash_at(0x03, at, 1);
	while (n--) *to++ = spi(FLASH, 0, n);
}

static u32 crc16(const u8 *p, u32 n)
{
	u32 crc = 0xFFFF;
	while (n--) {
		crc ^= *p++;
		for (u32 i = 0; i < 8; i++) crc = crc & 1 ? crc >> 1 ^ 0xA001 : crc >> 1;
	}
	return crc;
}

static int good(u8 *s, int extended)
{
	if (crc16(s, 0x70) != half(s + 0x72) || half(s + 0x70) > 0x7F) return 0;
	if (!extended) return 1;
	u32 language = s[0x75], known = half(s + 0x76), country = REG8(0x02FFFE1D);
	if (crc16(s + 0x74, 0x8A) != half(s + 0xFE) || language > 15 || !(known >> language & 1)) return 0;
	// Chinese and Korean are too new for the usual place, but games for these countries look for them there
	if ((country == 0x80 && known >> 6 & 1) || (country == 0x40 && known >> 7 & 1)) s[0x64] = (s[0x64] & ~7) | (language & 7);
	return 1;
}

// Channels for wireless play between DSes, 5 or more apart: the lowest, the highest and one halfway. If that one isn't
// allowed the nearest that is, first the higher one
static u32 channels(u32 allowed)
{
	u32 low = 0, high = 12, middle;
	if (!allowed) return 0;
	while (!(allowed >> low & 1)) low++;
	while (!(allowed >> high & 1)) high--;
	if (high < low + 5) return 1 << low;
	for (u32 d = 0; ; d++) {
		middle = (low + high) / 2 + d;
		if (allowed >> middle & 1) break;
		middle -= 2 * d;
		if (allowed >> middle & 1) break;
	}
	if (middle < low + 5 || middle + 5 > high) middle = low;
	return 1 << low | 1 << middle | 1 << high;
}

static void load_settings(void)
{
	u8 head[0x40], copy[2][0x100], *s = 0;
	flash_read(0, head, sizeof head);
	flash_read(half(head + 0x20) * 8, copy[0], sizeof copy);

	int extended = head[0x1D] != 0xFF && head[0x1D] & 0x50;
	int first = good(copy[0], extended), second = good(copy[1], extended);
	if (first) s = copy[0];
	if (second && (!first || half(copy[1] + 0x70) == ((half(copy[0] + 0x70) + 1) & 0x7F))) s = copy[1];  // the newer one

	if (s) {  // nothing behind the nickname and the message
		for (u32 i = half(s + 0x1A); i < 10; i++) s[0x06 + 2 * i] = s[0x07 + 2 * i] = 0;
		for (u32 i = half(s + 0x50); i < 26; i++) s[0x1C + 2 * i] = s[0x1D + 2 * i] = 0;
	}
	for (u32 i = 0; i < 0x74; i++) REG8(0x02FFFC80 + i) = s ? s[i] : 0;
	for (u32 i = 0; i < 6; i++) REG8(0x02FFFCF4 + i) = head[0x36 + i];  // the wireless address
	REG16(0x02FFFCFA) = channels(half(head + 0x3C) >> 1 & 0x1FFF);
}

// ---- power
static u32 power_get(u32 reg)
{
	spi(POWER_CHIP, reg | 0x80, 1);
	return spi(POWER_CHIP, 0, 0);
}

static void power_put(u32 reg, u32 v)
{
	spi(POWER_CHIP, reg, 1);
	spi(POWER_CHIP, v, 0);
}

// Register 0. Bit 0: sound amplifier, 2 and 3: lower and upper backlight, 4: LED blinks, 5: fast, 6: switches off
static void power_bits(u32 off, u32 on) { power_put(0, (power_get(0) & ~off) | on); }

// The power LED. 1: steady, 2: blinks slowly, 3: fast; 4 to 15 are patterns on a DS, here they blink slowly.
// A new mode shows at the next VBlank
static u32 led, led_shown;

static void led_show(void)
{
	led_shown = led;
	power_bits(0x30, led == 1 ? 0 : led == 3 ? 0x30 : 0x10);
}

static void led_job(const u16 *p) { (void)p; led_show(); }

static void led_frame(void)
{
	if (!led) led = 1;
	if (led != led_shown && queue(led_job, nothing)) led_shown = led;
}

static u32 power_ask(u32 what)
{
	switch (what) {
	case 0: return power_get(1) & 1;           // battery low
	case 1: return power_get(1) & 1 ? 1 : 5;   // a DSi's battery level, 0 to 5. A DS only knows low and good
	case 2: return 0;                          // a DSi's charger, 1: charging. A DS can't tell
	case 3: return power_get(0) & 0x0C;
	case 4: return power_get(0) & 1;
	case 5: return 0;
	case 6: return power_get(2) & 1;
	case 7: return power_get(3) & 3;
	case 8: return led;
	case 9: return 31 + 12 * (power_get(3) & 3);
	default: return 2;
	}
}

static u32 power_control(u32 what, u32 v)
{
	static const u8 bits[4] = {0x04, 0x08, 0x0C, 0x01};
	switch (what) {
	case 0x01: led = 1; led_show(); break;
	case 0x02: led = 3; led_show(); break;
	case 0x03: led = 2; led_show(); break;
	case 0x04: case 0x06: case 0x08: case 0x0A: power_bits(0, bits[(what - 4) >> 1]); break;
	case 0x05: case 0x07: case 0x09: case 0x0B: power_bits(bits[(what - 4) >> 1], 0); break;
	case 0x0F: return power_ask(v);
	case 0x10: power_put(2, v & 1); break;  // microphone amplifier
	case 0x11: power_put(3, v & 3); break;  // and its gain
	case 0x12: if (v < 16) led = v; break;
	case 0x16: power_put(3, v < 37 ? 0 : v < 49 ? 1 : v < 61 ? 2 : 3); break;
	case 0x17: return 2;
	case 0x18: return power_get(v & 0x7F);
	case 0x19: power_put(v >> 8 & 0x7F, v & 0xFF); break;
	}
	return 0;
}

// Slowly, so that the speakers don't pop
static void sound_off(void)
{
	SOUNDCNT &= 0x7FFF;
	bios_bias(0, 0x80);
	wait_us(7822);
	power_bits(0x01, 0);
	POWCNT2 &= ~1;
}

static void sound_on(void)
{
	POWCNT2 |= 1;
	power_bits(0, 0x01);
	bios_bias(1, 0x100);
	wait_us(15000);
	SOUNDCNT |= 0x8000;
}

static void switch_off(void)
{
	files_write_out();
	lock();
	send_answers();
	sound_off();
	power_bits(0, 0x40);
	for (;;) ;
}

// how: bits 0-4 what wakes the DS, bits 6 and 7 whether the upper and lower backlight are on afterwards
static void sleep(u32 how, u32 keys)
{
	static const u8 interrupt[5] = {12, 7, 22, 20, 13};  // keys, clock, lid, DS card, GBA slot
	u32 wake = 0, old, ie, power;
	files_write_out();  // the console may be switched off while it sleeps
	old = lock();
	send_answers();
	ie = IE;
	for (u32 i = 0; i < 5; i++) if (how >> i & 1) wake |= 1 << interrupt[i];
	IF = wake & ~ie;  // nobody took note of these so far: the lid was opened some time ago, say

	power = power_get(0);
	power_put(0, (power & ~0x30) | 0x10);
	sound_off();
	if (how & 1) KEYCNT = keys | 0x4000;
	if (how & 2) RCNT = 0x8100;
	IE = wake;
	for (u32 dma = 0x040000B8; dma < 0x040000E8; dma += 12)
		if (REG32(dma) >> 25 & 1) REG32(dma) &= 0x7FFFFFFF;  // it repeats
		else while (REG32(dma) >> 31) ;
	bios_sleep();

	power_put(0, (power & ~0x0C) | (how & 0x40 ? 0x08 : 0) | (how & 0x80 ? 0x04 : 0));
	sound_on();
	IE = ie;
	answer(POWER, 0x6300, 0);  // awake; not in the usual form
	unlock(old);
}

static void power_job(const u16 *p)
{
	u32 c = p[0] >> 8, what = p[0] & 0xFF;
	if (c == 0x62) {
		reply(c, OK);
		sleep(what, p[1]);
	} else if (what == 0x0E || what == 0x13 || what == 0x14) {
		reply(c, OK);
		switch_off();
	} else {
		u32 value = power_control(what, p[1]);
		reply(c, value);
	}
}

static void power_message(u32 data, u32 err)
{
	static u16 p[16];
	if (err || !complete(p, data)) return;
	u32 c = p[0] >> 8;
	if (c == 0x60) reply(c, OK);
	else if (c != 0x61 && c != 0x62) answer(POWER, ANSWER(c, UNKNOWN), 0);
	else if (!queue(power_job, p)) answer(POWER, ANSWER(c, 0xFF), 1);
}

// ---- touch screen
// A sample: X in bits 11-0, Y in bits 23-12 as the chip measures them, and:
enum { PEN = 1 << 24, NO_X = 1 << 25, NO_Y = 1 << 26 };

static u32 pen_was_down;  // for sure, at the end of the last sample
static u32 range, least_range;  // how far apart readings may be; the range adapts to a bad screen or a shaky hand
static u32 shaky, steady, narrowed;

static void put_sample(u32 s)
{
	u32 old = lock();
	REG16(0x02FFFFAA) = s;
	REG16(0x02FFFFAC) = s >> 16;
	unlock(old);
}

static u32 pen(void)  // 0: up, 1: down, 2: down, but only at the second look
{
	convert(0x84);  // switches the pen signal on
	if (!(EXTKEYIN & 0x40)) return 1;
	if (!pen_was_down) return 0;
	convert(0x84);
	return EXTKEYIN & 0x40 ? 0 : 2;
}

// The position along one axis: five readings, of which three must agree
enum { UNSURE = 1 << 12 };

static u32 position(u32 command, u32 *spread)
{
	u32 t[5], low = 0xFFF, high = 0;
	spi(TOUCH_CHIP, command, 1);
	for (u32 i = 0; i < 5; i++) {
		u32 v = spi(TOUCH_CHIP, 0, 1) << 8;
		v |= spi(TOUCH_CHIP, command, 1);  // the next command goes out while the rest of the answer comes in
		t[i] = v = v >> 3 & 0xFFF;
		if (v < low) low = v;
		if (v > high) high = v;
	}
	spi(TOUCH_CHIP, 0, 0);
	if (high - low > *spread) *spread = high - low;

	for (u32 i = 0; i < 3; i++) {
		u32 sum = 2 * t[i], near = 0;
		for (u32 k = i + 1; k < 5 && near < 2; k++) {
			u32 apart = t[k] > t[i] ? t[k] - t[i] : t[i] - t[k];
			if (apart <= range) sum += t[k], near++;
		}
		if (near == 2) return sum >> 2 & 0xFF8;
	}
	return UNSURE | ((t[0] + t[4]) >> 1 & 0xFF8);
}

static void adapt(u32 s, u32 spread)
{
	u32 just_narrowed = narrowed;
	narrowed = 0;
	if (!(s & PEN)) shaky = steady = 0;
	else if (s & (NO_X | NO_Y)) {
		steady = 0;
		if (++shaky < 4 && !just_narrowed) return;
		shaky = 0;
		if (range < 35) range++;
	} else if (spread < range / 2) {
		shaky = 0;
		if (++steady < 4) return;
		steady = 0;
		if (range > least_range) range--, narrowed = 1;
	} else shaky = steady = 0;
}

static u32 touch(void)
{
	u32 s = NO_X | NO_Y, spread = 0, before = pen(), after = 0;
	if (before) {
		u32 x = position(0xD1, &spread), y = position(0x91, &spread);
		s = (x & 0xFFF) | (y & 0xFFF) << 12 | (x & UNSURE ? NO_X : 0) | (y & UNSURE ? NO_Y : 0);
		for (u32 i = 13; i--; ) spi(TOUCH_CHIP, 0, i);  // time for the pen signal to settle
		after = pen();
		if (before == 2 || after == 2) s |= NO_X | NO_Y;
		if (after) s |= PEN;
	}
	pen_was_down = after == 1;
	adapt(s, spread);
	return s;
}

static void touch_job(const u16 *p) { (void)p; put_sample(touch()); reply(0x00, OK); }

// Automatic samples, up to four a frame, each at its line
static volatile u32 auto_touch;
static u32 touch_line[4];

// If the ARM9 doesn't listen, only the message is lost; the sample is in shared memory
static void sample_taken(u32 i) { tell(TOUCH, ANSWER(0x10, i), 0); }

static void auto_touch_job(const u16 *p)
{
	if (auto_touch != ON) return;
	put_sample(touch());
	sample_taken(p[0]);
}

static void touch_due(u32 i)
{
	u32 late = DISPLAY_LINE + 263 - touch_line[i];
	if (late >= 263) late -= 263;
	if (auto_touch != ON || late > 10) return;
	u16 p[16] = {(u16)i};
	if (queue(auto_touch_job, p)) return;
	put_sample((REG16(0x02FFFFAC) << 16 & PEN) | NO_X | NO_Y);  // the pen as it was
	sample_taken(i);
}

static void touch_due0(void) { touch_due(0); }
static void touch_due1(void) { touch_due(1); }
static void touch_due2(void) { touch_due(2); }
static void touch_due3(void) { touch_due(3); }

static void touch_start_job(const u16 *p)
{
	static const u8 later_by[4][4] = {{0}, {0, 131}, {0, 87, 175}, {0, 65, 131, 197}};  // spread over 263 lines
	static void (*const due[4])(void) = {touch_due0, touch_due1, touch_due2, touch_due3};
	u32 n = p[0] & 0xFF;
	auto_touch = ON;
	for (u32 i = 0; i < n; i++) {
		u32 at = p[1] + later_by[n - 1][i];
		if (at >= 263) at -= 263;
		if (at >= 200 && at < 215) at = 215;
		touch_line[i] = at;
		on_line(i, at, due[i]);
	}
	reply(0x01, OK);
}

static void touch_stop_job(const u16 *p)
{
	(void)p;
	for (u32 i = 0; i < 4; i++) on_line(i, 0, 0);
	auto_touch = OFF;
	reply(0x02, OK);
}

static void touch_message(u32 data, u32 err)
{
	static u16 p[16];
	if (err || !complete(p, data)) return;
	u32 c = p[0] >> 8, n = p[0] & 0xFF;
	switch (c) {
	case 0x00: in_turn(touch_job, p); break;
	case 0x01:
		if (!n || n > 4 || p[1] > 262) reply(c, BAD);
		else if (auto_touch != OFF) reply(c, NOT_NOW);
		else if (in_turn(touch_start_job, p)) auto_touch = STARTING;
		break;
	case 0x02:
		if (auto_touch != ON) reply(c, NOT_NOW);
		else if (in_turn(touch_stop_job, p)) auto_touch = STOPPING;  // drops the samples still in the line
		break;
	case 0x03:
		if (n) range = least_range = n;
		reply(c, n ? OK : BAD);
		break;
	default: reply(c, UNKNOWN);
	}
}

// ---- microphone
#define NEWEST_AT 0x02FFFF90  // the newest sample's address; 0: none yet
#define NEWEST    0x02FFFF94  // and the sample

enum { WIDE = 1, SIGNED = 2, GAPS_ARE_ONES = 4, ENDLESS = 16 };  // argument of a request; WIDE: 12 bits, else 8

// The amplifier's zero line is a little off the middle: the mean of many samples shows how far
static struct { s32 off; u32 sum, count; } zero[2];

static u32 hear(u32 format)
{
	u32 wide = format & WIDE, v = convert(wide ? 0xE4 : 0xEC);
	s32 step = wide ? 0x10 : 1, limit = wide ? 0xC00 : 12, middle = wide ? 0x8000 : 0x80, r;
	v = wide ? (v & 0x7FF8) << 1 : v >> 7 & 0xFF;
	r = (s32)v - zero[wide].off;
	if (r < 0) r = 0;
	if (r > 2 * middle - step) r = 2 * middle - step;

	zero[wide].sum += v;
	if (++zero[wide].count == (wide ? 256 : 4096)) {
		s32 off = (s32)(zero[wide].sum >> (wide ? 8 : 12)) - middle;
		if (off >= zero[wide].off + step && zero[wide].off < limit) zero[wide].off += step;
		else if (off <= zero[wide].off - step && zero[wide].off > -limit) zero[wide].off -= step;
		zero[wide].sum = zero[wide].count = 0;
	}
	return format & SIGNED ? r ^ middle : r;
}

static void hear_job(const u16 *p)
{
	REG16(NEWEST) = hear(p[0]);
	REG32(NEWEST_AT) = NEWEST;
	reply(0x40, OK);
}

// A recording: timer 3 sets the pace
static volatile u32 recording;
static u32 format, buffer, length, place, last, odd, low_byte;

static void timer_start(u32 period)
{
	u32 scale = 0;  // counts in 1, 64, 256 or 1024
	if (period >= 0x1000000) scale = 3, period >>= 10;
	else if (period >= 0x400000) scale = 2, period >>= 8;
	else if (period >= 0x10000) scale = 1, period >>= 6;
	TIMER3 = 0;
	TIMER3 = (0xC0 | scale) << 16 | (-period & 0xFFFF);
}

static void record_end_job(const u16 *p) { (void)p; recording = OFF; reply(0x51, OK); }

static void record(void)  // the timer's interrupt
{
	if (recording != ON) return;
	if (!bus_in_use) last = hear(format);
	else if (format & GAPS_ARE_ONES) last = format & WIDE ? 0xFFFF : 0xFF;

	u32 v = last, at = buffer + place;
	if (!(format & WIDE)) {  // two samples to a halfword
		odd ^= 1;
		if (odd) { low_byte = v; return; }
		v = low_byte | v << 8;
	}
	REG16(at) = v;
	REG32(NEWEST_AT) = at;
	REG16(NEWEST) = v;
	place += 2;
	if (place < length) return;

	place = 0;
	if (format & ENDLESS) reply(0x51, OK);
	else if (queue(record_end_job, nothing)) {
		TIMER3 = 0;
		recording = STOPPING;
	} else reply(0x51, NO_ROOM);  // another round
}

static void record_start_job(const u16 *p)
{
	u32 old = lock();
	format = p[0];
	buffer = LONG(1) & ~1;
	length = LONG(3);
	place = last = odd = 0;
	recording = ON;
	timer_start(LONG(5));
	unlock(old);
	reply(0x41, OK);
}

static void record_stop_job(const u16 *p) { (void)p; recording = OFF; reply(0x42, OK); }

static void microphone_message(u32 data, u32 err)
{
	static u16 p[16];
	if (err || !complete(p, data)) return;
	u32 c = p[0] >> 8, first = LONG(1);  // where the buffer starts, or a new period
	switch (c) {
	case 0x40:
		REG32(NEWEST_AT) = 0;
		REG16(NEWEST) = 0;
		in_turn(hear_job, p);
		break;
	case 0x41:
		if (first >> 24 != 2 || LONG(3) >= 0x03000000 - first || LONG(5) >> 26) reply(c, BAD);
		else if (recording != OFF) reply(c, NOT_NOW);
		else {
			REG32(NEWEST_AT) = 0;
			REG16(NEWEST) = 0;
			if (in_turn(record_start_job, p)) recording = STARTING;
		}
		break;
	case 0x42:
		if (recording != ON) reply(c, NOT_NOW);
		else if (in_turn(record_stop_job, p)) {
			TIMER3 = 0;
			recording = STOPPING;
		}
		break;
	case 0x43:
		if (recording != ON) reply(c, NOT_NOW);
		else if (first >> 26) reply(c, BAD);
		else {
			timer_start(first);
			reply(c, OK);
		}
		break;
	default: reply(c, UNKNOWN);
	}
}

void spi_start(void)
{
	load_settings();
	range = least_range = 20;
	led = 1;
	convert(0x84);
	TIMER3 = 0;
	on_interrupt(6, record);
	on_vblank(led_frame);
	serve(TOUCH, touch_message);
	serve(MICROPHONE, microphone_message);
	serve(POWER, power_message);
	serve(SETTINGS, settings_message);
}
