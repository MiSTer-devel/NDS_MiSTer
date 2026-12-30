// The sound service's outside: what the ARM9 sends, when things happen, and what it gets to read. See sound.h.
//
// A message is the address of a list of commands, or 0: do a round now. A command is six words: the address of the next
// one, its number, and up to four arguments. Lists wait for the next round:
//
//   1. write to the chip what the last round worked out
//   2. carry out the lists that have come
//   3. players: due steps of their sequences
//   4. channels: envelope, pitch, volume and pan of each note
//   5. tell the ARM9 which channels are on
//
// So a note sounds one period after its step, but always at the same distance, however long the work takes.
//
// The ARM9 reads our answers in a block of its own, whose address it gives:
//
//   +000  lists done
//   +004  players at work, a bit each
//   +008  channels on, a bit each (16 bits), captures on (16 bits)
//   +020  for each player, 24h bytes: 16 variables of 16 bits, steps done
//   +260  16 variables that all players share
#include <string.h>
#include "sound.h"

#define POWCNT2  REG16(0x04000304)
#define MASTER   REG8(0x04000500)  // volume
#define MIXER    REG8(0x04000501)  // routes; bit 7: on
#define CAPTURE(i)        REG8(0x04000508 + (i))
#define CAPTURES          REG16(0x04000508)
#define CAPTURE_TO(i)     REG32(0x04000510 + 8 * (i))
#define CAPTURE_LENGTH(i) REG16(0x04000514 + 8 * (i))
#define TIMER1       REG32(0x04000104)
#define TIMER1_AGAIN REG16(0x04000104)  // where it starts after its next overflow
#define TIMER2       REG32(0x04000108)
#define RUN 0xC10000     // counts at 1/64 of the clock, as now() does; an interrupt at the overflow
#define PERIOD 2728      // 5.2 ms

State state;
u32 status;

// ---- variables and random numbers
u32 variable(u32 player, u32 n)
{
	if (!status || n > 31) return 0;
	return status + (n < 16 ? 0x20 + 0x24 * player : 0x260 - 0x20) + 2 * n;
}

u32 random_number(void)
{
	static u32 x = 0x12345678;
	x = x * 0x19660D + 0x3C6EF35F;
	return x >> 16;
}

// ---- alarms: messages at fixed times, by which a game refills its streams
static void set_alarm_timer(void)  // for the next one; with interrupts off
{
	u64 at = ~0ull, here = now();
	TIMER2 = 0;
	for (u32 i = 0; i < 8; i++) if (state.alarm[i].running && state.alarm[i].next < at) at = state.alarm[i].next;
	if (at == ~0ull) return;
	u32 wait = at <= here ? 1 : at - here > 0xFFFF ? 0xFFFF : (u32)(at - here);
	TIMER2 = RUN | (0x10000 - wait);
}

static void ring(void)
{
	u64 here = now();
	for (u32 i = 0; i < 8; i++) {
		Alarm *a = &state.alarm[i];
		if (!a->running || a->next > here) continue;
		if (a->waiting < 255) a->waiting++;
		while (a->waiting && tell(7, i | a->id << 8, 0)) a->waiting--;  // else when it goes off again
		a->next = a->period[0] ? a->next + a->period[0] : ~0ull;  // it counts as running until it is stopped
	}
	set_alarm_timer();
}

static void stop_alarm(Alarm *a)
{
	if (!a->running) return;
	a->running = 0;
	a->id++;  // so the ARM9 can tell a message that was on its way
}

static void set_alarm(Alarm *a, u32 delay, u32 period, u32 id)
{
	u32 old = lock();
	stop_alarm(a);
	a->delay[0] = delay;
	a->period[0] = period;
	a->id = id;
	a->waiting = 0;
	unlock(old);
}

static void start_alarms(u32 which)
{
	u32 old = lock();
	EACH(i, 8, which) {
		state.alarm[i].next = now() + state.alarm[i].delay[0];
		state.alarm[i].running = 1;
	}
	set_alarm_timer();
	unlock(old);
}

static void stop_alarms(u32 which)
{
	u32 old = lock();
	EACH(i, 8, which) stop_alarm(&state.alarm[i]);
	set_alarm_timer();
	unlock(old);
}

// ---- commands
static void report_channels(void)
{
	u32 on = 0;
	if (!status) return;
	for (u32 i = 0; i < 16; i++) on |= REG32(CHIP(i)) >> 31 << i;
	REG16(status + 8) = on;
	REG16(status + 0x0A) = CAPTURE(0) >> 7 | CAPTURE(1) >> 7 << 1;
}

static void start(u32 channels, u32 captures, u32 alarms)
{
	EACH(i, 16, channels) REG8(CHIP(i) + 3) |= 0x80;
	if ((captures & 3) == 3) CAPTURES |= 0x8080;  // both in the same moment
	else EACH(i, 2, captures) CAPTURE(i) |= 0x80;
	start_alarms(alarms);
	report_channels();
}

static void stop(u32 channels, u32 captures, u32 alarms, u32 keep_level)
{
	stop_alarms(alarms);
	EACH(i, 16, channels) REG32(CHIP(i)) = (REG32(CHIP(i)) & 0x7FFFFFFF) | (keep_level & 1) << 15;
	EACH(i, 2, captures) CAPTURE(i) = 0;
	report_channels();
}

static void set_up_sample(u32 a, u32 b, u32 c, u32 d)
{
	u32 i = a & 15;
	chip_control(i, (c >> 24 & 0x7F) | (c >> 22 & 3) << 8, d >> 16 & 0x7F, (d >> 26 & 3) << 27 | (d >> 24 & 3) << 29);
	REG16(CHIP(i) + 8) = -(a >> 16);
	REG16(CHIP(i) + 0x0A) = d;
	REG32(CHIP(i) + 0x0C) = c & 0x3FFFFF;
	REG32(CHIP(i) + 4) = b & 0x7FFFFFF;
}

static void set_up_generator(u32 i, u32 b, u32 c, u32 duty)
{
	chip_control(i & 15, b & 0x37F, c & 0x7F, 3u << 29 | (duty & 7) << 24);
	REG16(CHIP(i & 15) + 8) = -(c >> 8);
}

static void set_up_capture(u32 to, u32 length, u32 c)
{
	u32 i = c >> 31;
	CAPTURE(i) = (c >> 27 & 3) | (~c >> 29 & 1) << 2 | (c >> 30 & 1) << 3;
	CAPTURE_TO(i) = to;
	CAPTURE_LENGTH(i) = length;
}

static void write_record(void *record, u32 size, u32 offset, u32 v, u32 bytes)
{
	if ((bytes == 1 || bytes == 2 || bytes == 4) && offset < size && offset + bytes <= size) memcpy((u8 *)record + offset, &v, bytes);
}

static void stop_players(u32 first, u32 last, int by_bank)  // that use something the ARM9 wants to throw away
{
	for (u32 n = 0; n < 16; n++) {
		Player *p = &state.player[n];
		int uses = by_bank && p->bank >= first && p->bank <= last;
		if (!(p->flags & USED)) continue;
		for (u32 i = 0; i < 16 && !by_bank; i++) {
			const Track *t = track_of(p, i);
			if (t && t->at >= first && t->at <= last) uses = 1;
		}
		if (uses) player_stop(p);
	}
}

static void silence_samples(u32 first, u32 last)
{
	for (u32 i = 0; i < 16; i++) {
		const Channel *c = &state.channel[i];
		if (c->flags & USED && c->kind == SAMPLES && c->data >= first && c->data <= last) REG32(CHIP(i)) = REG32(CHIP(i)) & 0x7FFFFFFF;
	}
}

static void copy_out(u32 to)
{
	memcpy(&AT(u8, to), &state, sizeof state);
	for (u32 i = 0; i < 16; i++) AT(u32, to + sizeof state + 4 * i) = REG32(CHIP(i));
	AT(u32, to + 0x11C0) = ADDRESS(&state);
	AT(u32, to + 0x11C4) = reserved;
}

static void restart_timer(void)
{
	TIMER1 = 0;
	TIMER1 = RUN;  // the first round after 125 ms
	TIMER1_AGAIN = -PERIOD;
}

static void command(u32 number, u32 a, u32 b, u32 c, u32 d)
{
	Player *p = &state.player[a & 15];
	switch (number) {
	case 0x00:
	case 0x02:
		player_prepare(a & 15, b, c, d);
		if (number == 2) break;
		// fall through
	case 0x03: if (p->flags & USED) p->flags |= RUNNING; break;
	case 0x01: player_stop(p); break;
	case 0x04: player_pause(p, b); break;
	case 0x05:
		if (p->flags & USED) player_skip(p, b);
		restart_timer();
		break;
	case 0x06: write_record(p, sizeof *p, b, c, d); break;
	case 0x07: EACH(i, 16, b) if (track_of(p, i)) write_record(track_of(p, i), sizeof(Track), c, d, a >> 24); break;
	case 0x08: EACH(i, 16, b) if (track_of(p, i)) track_mute(p, track_of(p, i), c); break;
	case 0x09:
		EACH(i, 16, b) if (track_of(p, i)) {
			track_of(p, i)->channels = c;
			track_of(p, i)->flags |= OWN_CHANNELS;
		}
		break;
	case 0x0A: if (status && b < 16) REG16(variable(a & 15, b)) = c; break;
	case 0x0B: if (status && a < 16) REG16(variable(0, 16 + a)) = b; break;
	case 0x0C: start(a, b, c); break;
	case 0x0D: stop(a, b, c, d); break;
	case 0x0E: set_up_sample(a, b, c, d); break;
	case 0x0F: set_up_generator(a, b, c, d); break;
	case 0x10: set_up_generator(a, b, c, 0); break;
	case 0x11: set_up_capture(a, b, c); break;
	case 0x12: set_alarm(&state.alarm[a & 7], b, c, d); break;
	case 0x13: EACH(i, 16, a) REG16(CHIP(i) + 8) = -b; break;
	case 0x14: EACH(i, 16, a) chip_set_volume(i, b | c << 8); break;
	case 0x15: EACH(i, 16, a) chip_set_pan(i, b); break;
	case 0x16: chip_wide(a); break;
	case 0x17: MASTER = a; break;
	case 0x18: chip_force_pan(a); break;
	case 0x19: MIXER = (MIXER & 0x80) | a | b << 2 | c << 4 | d << 5; break;
	case 0x1A:
		EACH(i, 16, a & ~reserved) channel_silence(&state.channel[i]);
		if (b & 1) reserved_for_own |= a & 0xFFFF;
		else reserved |= a & 0xFFFF;
		break;
	case 0x1B:
		if (b & 1) reserved_for_own &= ~a;
		else reserved &= ~a;
		break;
	case 0x1C: EACH(i, 16, a & ~reserved) channel_silence(&state.channel[i]); break;
	case 0x1D: status = a; break;
	case 0x1E: stop_players(a, b, 0); break;
	case 0x1F: stop_players(a, b, 1); break;
	case 0x20: silence_samples(a, b); break;
	case 0x21: copy_out(a); break;
	}
}

#define MOST_COMMANDS 1000  // in a list; games send up to 60. One that is linked in a circle must not hold us for ever

static void carry_out(u32 list)
{
	for (u32 n = 0; list && n < MOST_COMMANDS; n++) {  // the ARM9 may use a command again as soon as the list is done, so read all of it first
		u32 w[6];
		memcpy(w, &AT(const u32, list), sizeof w);
		list = w[0];
		command(w[1], w[2], w[3], w[4], w[5]);
	}
	if (status) REG32(status) = REG32(status) + 1;
}

// ---- rounds
#define LISTS 8
#define ROUNDS 8
static u32 lists[LISTS], first_list, lists_waiting;
static u32 rounds_waiting, with_period;  // bit 0 of with_period: the next one is a period's, not one the ARM9 asked for

static u32 next_list(void)
{
	u32 list = 0, old = lock();
	if (lists_waiting) {
		list = lists[first_list];
		first_list = (first_list + 1) % LISTS;
		lists_waiting--;
	}
	unlock(old);
	return list;
}

static void do_round(u32 period)
{
	channels_write();
	for (u32 list; (list = next_list());) carry_out(list);
	players_run(period);
	channels_run(period);
	report_channels();
	random_number();  // so that it depends on the time as well
}

static void work(void)
{
	for (;;) {
		u32 old = lock(), waiting = rounds_waiting, period = with_period & 1;
		if (waiting) {
			rounds_waiting--;
			with_period >>= 1;
		}
		unlock(old);
		if (!waiting) return;
		do_round(period);
	}
}

static void ask_for_round(u32 period)
{
	if (rounds_waiting == ROUNDS) return;
	with_period |= period << rounds_waiting++;
	soon(work);
}

static void period_over(void) { ask_for_round(1); }

static void message(u32 data, u32 err)
{
	(void)err;
	if (!data) ask_for_round(0);
	else if (data >= 0x02000000 && lists_waiting < LISTS) lists[(first_list + lists_waiting++) % LISTS] = data;
}

void sound_start(void)
{
	for (u32 i = 0; i < 16; i++) state.channel[i].number = state.player[i].number = i;
	serve(7, message);
	POWCNT2 |= 1;
	MIXER = 0x80;
	MASTER = 0x7F;
	on_interrupt(4, period_over);
	on_interrupt(5, ring);
	restart_timer();
}
