// The system part of our ARM7 program for DSi games: start, messages, interrupts, the main loop, and what both CPUs
// keep in shared memory. The services are in the other files.
//
// The ARM9 waits for us at the start, each time as long as it takes:
//
//   meeting 1, two counters    it is there, and has cleared its part of shared memory
//   PLACE_FREE = 4             it may use the memory we were loaded to
//   meeting 2, IPCSYNC         both sides' FIFOs are on
//   meeting 3, four bytes      shared memory is ready
//   SERVED                     a bit for every message type we take. Games wait for those they need
#include "system.h"

#define DISPSTAT   REG16(0x04000004)
#define VCOUNT     REG16(0x04000006)
#define DMACNT(i)  REG32(0x040000B8 + 12 * (i))
#define TIMER0     REG32(0x04000100)
#define RCNT       REG16(0x04000134)
#define EXTKEYIN   REG16(0x04000136)
#define IPCSYNC    REG16(0x04000180)
#define FIFOCNT    REG16(0x04000184)
#define FIFO_OUT   REG32(0x04000188)
#define FIFO_IN    REG32(0x04100000)
#define IME        REG32(0x04000208)
#define IE         REG32(0x04000210)
#define IF         REG32(0x04000214)
#define SOUND(i)   REG32(0x04000400 + 16 * (i))
#define SOUNDBIAS  REG32(0x04000504)

#define HANDLER    REG32(0x0380FFFC)  // the BIOS calls it at an interrupt

// shared memory
#define COUNTER9   REG16(0x02FFFC24)
#define COUNTER7   REG16(0x02FFFC26)
#define PLACE_FREE REG16(0x02FFFC28)
#define GBA_CARD   REG8(0x02FFFC35)
#define FRAMES     REG32(0x02FFFC3C)
#define ORIGIN     REG16(0x02FFFC40)
#define ROOM(i)    REG32(0x02FFFDA0 + 4 * (i))  // free memory, from here
#define ROOM_END(i) REG32(0x02FFFDC4 + 4 * (i)) // to here
#define SERVED     REG32(0x02FFFF8C)
#define BUTTONS    REG16(0x02FFFFA8)
#define NUMBERS    REG32(0x02FFFFB8)            // for locks: a set bit is a free number, bit 31 is 80h
#define NUMBERS_2  REG32(0x02FFFFBC)
#define SLOT_LOCK  0x02FFFFE8
#define MEETING    ((volatile u8 *)0x02FFFFF0)
#define RAM_SIZE   REG16(0x02FFFFFA)
#define RESTART_AT REG32(0x02FFFE34)

enum { VBLANK = 0, VCOUNT_MATCH = 2, TIMER_0 = 3, FIFO_SENT = 17, FIFO_CAME = 18 };

u32 swap(u32 v, volatile u32 *at);
void halt(void);
void interrupt_entry(void);

// ---- messages
#define ANSWERS 128
#define OWED    40  // the most answers we can owe for requests we took: 16 for files, 16 for the SPI bus, a few others

static void (*service[32])(u32 data, u32 err);
static u32 answers[ANSWERS], first_answer;
static volatile u32 answers_waiting;
static u32 words_left;  // in the ARM9's FIFO, as we had no room for the answers

static void nothing(u32 data, u32 err) { (void)data; (void)err; }

static void feed(void)  // with interrupts off
{
	while (answers_waiting && !(FIFOCNT & 2)) {
		FIFO_OUT = answers[first_answer];
		first_answer = (first_answer + 1) % ANSWERS;
		answers_waiting--;
	}
	FIFOCNT = 0xC400 | (answers_waiting || words_left ? 4 : 0);  // on; tell us when a word comes, and when ours are gone
}

void answer(u32 type, u32 data, u32 err)
{
	u32 old = lock();
	if (answers_waiting < ANSWERS) answers[(first_answer + answers_waiting++) % ANSWERS] = type | (err & 1) << 5 | data << 6;
	feed();
	unlock(old);
}

int tell(u32 type, u32 data, u32 err)
{
	u32 old = lock();
	int room = ANSWERS - answers_waiting > 2 * OWED;
	if (room) answer(type, data, err);
	unlock(old);
	return room;
}

void send_answers(void)
{
	while (answers_waiting) {
		u32 old = lock();
		feed();
		unlock(old);
	}
}

void serve(u32 type, void (*message)(u32 data, u32 err))
{
	service[type] = message;
	SERVED |= 1u << type;
}

static void receive(void)
{
	words_left = 0;
	while (!(FIFOCNT & 0x100)) {
		if (ANSWERS - answers_waiting <= OWED) {  // the ARM9 doesn't listen, so it may wait as well
			words_left = 1;
			return;
		}
		u32 word = FIFO_IN, type = word & 31, err = word >> 5 & 1;
		if (service[type]) service[type](word >> 6, err);
		else if (type && !err) answer(type, word >> 6, 1);  // nobody here; never for an error, or it goes round forever
	}
}

static void words_sent(void)
{
	feed();
	receive();
}

// ---- interrupts
static void (*handler[32])(void);

static void (*soon_wanted)(void);
static u32 soon_runs;

void run_soon(void)  // interrupts are off before and after
{
	soon_runs = 1;
	while (soon_wanted) {
		void (*f)(void) = soon_wanted;
		soon_wanted = 0;
		unlock(0);
		f();
		lock();
	}
	soon_runs = 0;
}

void soon(void (*f)(void))
{
	u32 old = lock();
	soon_wanted = f;
	if (!old && !soon_runs) run_soon();  // no interrupt, whose end would do it
	unlock(old);
}

int interrupts(void)  // is run_soon() to be called?
{
	u32 set;
	while ((set = IE & IF)) {
		u32 bit = 0;
		while (!(set >> bit & 1)) bit++;
		IF = 1u << bit;
		if (handler[bit]) handler[bit]();
	}
	return soon_wanted && !soon_runs;
}

void on_interrupt(u32 bit, void (*f)(void))
{
	u32 old = lock();
	handler[bit] = f;
	if (f) {
		IF = 1u << bit;  // an old one
		IE |= 1u << bit;
	} else IE &= ~(1u << bit);
	unlock(old);
}

static void (*at_vblank[8])(void);

void on_vblank(void (*f)(void))
{
	u32 i = 0;
	while (i < 7 && at_vblank[i]) i++;
	at_vblank[i] = f;
}

static void vblank(void)
{
	FRAMES++;
	for (u32 i = 0; i < 8 && at_vblank[i]; i++) at_vblank[i]();
}

// The chip compares with one line only: always the next that somebody wants
#define LINES 263
#define SLOTS 9  // the last is ours, for the buttons
static struct { u32 line; void (*f)(void); } at_line[SLOTS];
static u32 armed;    // the line the chip waits for
static u32 reached;  // all up to this one are done

static u32 lines(u32 from, u32 to) { return to > from ? to - from : to + LINES - from; }  // 1 to LINES

static void run_lines(void)  // up to the armed one
{
	u32 from = reached, n = lines(from, armed);
	reached = armed;
	for (u32 i = 0; i < SLOTS; i++) if (at_line[i].f && lines(from, at_line[i].line) <= n) at_line[i].f();
}

static void arm_next(void)
{
	for (;;) {
		u32 wait = LINES + 1;
		for (u32 i = 0; i < SLOTS; i++) {
			if (!at_line[i].f) continue;
			u32 n = lines(reached, at_line[i].line);
			if (n < wait) wait = n;
		}
		if (wait > LINES) { DISPSTAT = 8; return; }
		// No interrupt comes at the line right after one that matched. Then the next will do
		if (wait == 1 && DISPSTAT & 4) wait = 2;
		armed = reached + wait;
		if (armed >= LINES) armed -= LINES;
		DISPSTAT = 0x28 | (armed & 0xFF) << 8 | armed >> 8 << 7;

		u32 here = VCOUNT;
		if (here == reached || lines(reached, here) < wait) return;
		IF = 1 << VCOUNT_MATCH;  // it has begun already, while others were served
		run_lines();
	}
}

static void line_begins(void)
{
	run_lines();
	arm_next();
}

void on_line(u32 slot, u32 line, void (*f)(void))
{
	u32 old = lock();
	if (IF & 1 << VCOUNT_MATCH) {  // the armed one, before we arm another
		IF = 1 << VCOUNT_MATCH;
		line_begins();
	}
	at_line[slot].line = line;
	at_line[slot].f = f;
	reached = VCOUNT;
	arm_next();
	unlock(old);
}

// ---- time
static u32 ticks_high;

static void timer_round(void) { ticks_high++; }

u64 now(void)
{
	u32 old = lock();
	u32 low = TIMER0 & 0xFFFF, high = ticks_high;
	if (IF & 1 << TIMER_0 && low < 0x8000) high++;  // it has just gone round, and nobody has counted that yet
	unlock(old);
	return (u64)high << 16 | low;
}

void bios_bias(u32 level, u32 delay)  // our free BIOS has the function but takes no notice of the level
{
	u32 at = SOUNDBIAS & 0x3FF, to = level ? 0x200 : 0;
	while (at != to) {
		at += at < to ? 1 : -1;
		SOUNDBIAS = (SOUNDBIAS & ~0x3FF) | at;
		wait_us(delay / 8);
	}
}

// ---- work outside interrupts
#define JOBS 32
static struct { void (*f)(u32); u32 arg; } jobs[JOBS];
static u32 first_job, jobs_waiting;

int later(void (*f)(u32), u32 arg)
{
	u32 old = lock();
	int room = jobs_waiting < JOBS;
	if (room) {
		u32 i = (first_job + jobs_waiting++) % JOBS;
		jobs[i].f = f;
		jobs[i].arg = arg;
	}
	unlock(old);
	return room;
}

static volatile u32 ending;  // the game wants to end, message 12
static void end(void);

static void main_loop(void)
{
	for (;;) {
		void (*f)(u32) = 0;
		u32 arg = 0;
		lock();
		if (jobs_waiting) {
			f = jobs[first_job].f;
			arg = jobs[first_job].arg;
			first_job = (first_job + 1) % JOBS;
			jobs_waiting--;
		} else if (ending) end();  // now that its last requests are done
		else halt();  // an interrupt ends it though they are off, so none can slip in before it
		unlock(0);
		if (f) f(arg);
	}
}

// ---- locks: a word in main RAM, 0 or the number of the CPU's program that has it, and the number once more
#define OUR_NUMBER 0x80

void take_slot(void)
{
	while (swap(OUR_NUMBER, &REG32(SLOT_LOCK))) wait_us(100);
	REG16(SLOT_LOCK + 4) = OUR_NUMBER;
}

void give_slot(void)
{
	REG16(SLOT_LOCK + 4) = 0;
	REG32(SLOT_LOCK) = 0;
}

// ---- the meetings
static void meet_by_counters(void)
{
	u32 before = COUNTER9;
	while (COUNTER9 == before) {
		COUNTER7++;
		wait_us(1);
	}
	COUNTER7++;
}

// We count down from 8 and the ARM9 says every number after us. The pace is ours, and it must not get too slow
static void meet_by_ipcsync(void)
{
	s32 n = 8;
	do {
		IPCSYNC = n << 8;
		wait_us(25);
		if ((s32)(IPCSYNC & 15) != n) n = 8;
	} while (--n >= 0);
}

// One side leads and counts in byte 0, the other repeats it in byte 1 until it has seen enough. Bytes 2 and 3 say that
// both are content
static void follow(void)
{
	volatile u8 *m = MEETING;
	u32 sum = 0;
	m[1] = 0;
	while (sum < 0x300) {
		u32 v = m[0];
		if (v != m[1]) sum += m[1] = v;
		wait_us(5);
	}
	m[3] = 0;
	m[2] = 1;
	while (!m[3]) wait_us(5);
}

static void lead(void)
{
	volatile u8 *m = MEETING;
	m[2] = 0;
	for (u32 n = 0; !m[2]; n++) {
		u32 v = 0x80 | (n & 15);
		m[0] = v;
		while (m[1] != v && !m[2]) wait_us(5);
	}
	m[3] = 1;
}

// ---- our own messages
enum { STOP = 0x2000, RESTART = 0x1000 };

static void game_message(u32 data, u32 err)
{
	(void)err;
	if (data == STOP || data == RESTART) ending = data;
}

static void end(void)  // with interrupts off, and for good
{
	IE = 0;
	REG32(SLOT_LOCK) = 0;  // the ARM9 may have stopped while it had the slot
	if (ending == STOP) for (;;) halt();

	// the ARM9 loads the game anew, and both start from the beginning
	for (u32 i = 0; i < 4; i++) DMACNT(i) = 0;
	for (u32 i = 0; i < 16; i++) SOUND(i) = 0;
	answer(12, RESTART, 0);
	send_answers();
	IPCSYNC = 1 << 8;
	while ((IPCSYNC & 15) != 1) ;
	IPCSYNC = 0;
	while ((IPCSYNC & 15) == 1) ;
	((void (*)(void))RESTART_AT)();
}

// The driver of a game card's save chip. A game from internal storage has no card, but asks for the answer. The word
// after a 0 is the address of the driver's block, whose first word is the result
static void card_message(u32 data, u32 err)
{
	static u32 *block, address_comes;
	(void)err;
	if (address_comes) {
		block = (u32 *)data;
		*block = 0;
	} else if (data && block) *block = 3;  // not supported
	address_comes = !address_comes && !data;
	if (!address_comes) answer(11, 1, 1);
}

// The GBA slot's driver says hello. There is never a card
static void gba_message(u32 data, u32 err)
{
	(void)err;
	if ((data & 0x3F) == 1) answer(13, 1, 0);
}

static void gba_clock_message(u32 data, u32 err)
{
	(void)err;
	if ((data & 0x3F) == 3) answer(17, 0x12, 0);
}

// A DSi's extra work RAM: which CPU has it. We have none, and say it is done
static void extra_ram_message(u32 data, u32 err)
{
	(void)data; (void)err;
	answer(18, 0, 1);
}

// ---- the buttons the ARM9 can't read: X, Y, the debug button (0: pressed) and the lid (1: closed)
static void read_buttons(void)
{
	u32 v = EXTKEYIN;
	BUTTONS = (v & 3) << 10 | (v & 8) << 10 | (v & 0x80) << 8;
}

// ---- the start
// Without its file a service does nothing. Sound is at least announced, or the games would wait for it
__attribute__((weak)) void clock_start(void) {}
__attribute__((weak)) void spi_start(void) {}
__attribute__((weak)) void sound_start(void) { serve(7, nothing); }
__attribute__((weak)) void files_start(void) {}
__attribute__((weak)) void random_start(void) {}
__attribute__((weak)) void camera_start(void) {}
__attribute__((weak)) void soundchip_start(void) {}

void system_start(void)
{
	meet_by_counters();

	// what a DSi's launcher leaves for both CPUs: its switches, where the user settings are, and that the game is
	// not on a card
	REG32(0x02FFFDF0) = 0x93FBFB06;
	REG32(0x02FFFDF4) = 0x0000F804;
	if (!REG32(0x02FFFDFC)) REG32(0x02FFFDFC) = 0x02000400;
	// the console comes from where the game was sold: America if it was there, else the first country in its header.
	// Regions: 0 Japan, America, Europe, Australia, China, 5 Korea; languages as in the user settings, a bit each
	static const u8 languages[8] = {0x01, 0x26, 0x3E, 0x02, 0x40, 0x80, 0x26, 0x26};
	u32 sold = REG32(0x02FFE1B0), region = 0;
	if (sold & 2 || !(sold & 0x3F)) region = 1;
	else while (!(sold >> region & 1)) region++;
	REG32(0x02FFFD68) = languages[region];
	REG8(0x02FFFD70) = region;
	ORIGIN = 3;
	RAM_SIZE = 4;  // 16 MB
	REG32(SLOT_LOCK) = REG32(SLOT_LOCK + 4) = 0;
	SERVED = 0;
	PLACE_FREE = 4;

	IE = 0;
	IF = ~0u;
	HANDLER = (u32)interrupt_entry;
	IME = 1;  // the CPU's own switch is still off
	on_interrupt(FIFO_CAME, receive);
	on_interrupt(FIFO_SENT, words_sent);
	FIFOCNT = 0xC408;  // on, and empty
	meet_by_ipcsync();

	// none of the memory that is ours is free
	ROOM(1) = ROOM_END(1) = 0x02F80000;
	ROOM(7) = ROOM_END(7) = 0x03800000;
	ROOM(8) = ROOM_END(8) = 0x03800000;
	NUMBERS = 0x7FFFFFFF;  // OUR_NUMBER is taken
	NUMBERS_2 = 0xFFFF0000;
	follow();
	lead();

	RCNT = 0x8000;  // so that EXTKEYIN can be read
	TIMER0 = 0xC10000;  // runs through at 1/64 of the clock
	on_interrupt(TIMER_0, timer_round);
	on_interrupt(VBLANK, vblank);
	on_interrupt(VCOUNT_MATCH, line_begins);
	FRAMES = 0;
	GBA_CARD = 0;
	read_buttons();
	on_line(SLOTS - 1, 188, read_buttons);  // shortly before most games look at them

	files_start();
	random_start();
	camera_start();
	soundchip_start();
	sound_start();
	clock_start();
	spi_start();
	// Last, as with 13 the driver of the GBA slot may take the slot at once
	serve(18, extra_ram_message);
	serve(11, card_message);
	serve(14, nothing);
	serve(16, nothing);
	serve(17, gba_clock_message);
	serve(13, gba_message);
	serve(12, game_message);
	main_loop();
}
