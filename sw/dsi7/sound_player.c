// Sequences: up to 16 players with 32 tracks between them. A track reads events (notes, waits, settings) from its file
// in main RAM, 48 steps to a quarter note, and passes its settings on to its sounding notes in every round.
#include "sound.h"

static int skipping;  // steps go by without notes

#define EACH_NOTE(c, t) for (Channel *c = IN_STATE(Channel, (t)->notes); c; c = IN_STATE(Channel, c->older))

// ---- the files: bytes, low first, also at odd addresses
static u32 byte(u32 a) { return AT(const u8, a); }
static u32 half(u32 a) { return byte(a) | byte(a + 1) << 8; }
static u32 word(u32 a) { return AT(const u32, a); }

static u32 next(Track *t) { return byte(t->at++); }
static s32 next_half(Track *t) { t->at += 2; return (s16)half(t->at - 2); }
static u32 next_offset(Track *t) { t->at += 3; return half(t->at - 3) | byte(t->at - 1) << 16; }

static u32 next_long(Track *t)  // 7 bits a byte; bit 7: more follows
{
	u32 v = 0, b;
	do { b = next(t); v = v << 7 | (b & 0x7F); } while (b & 0x80);
	return v;
}

// ---- tracks and their notes
Track *track_of(Player *p, u32 i) { return !(p->flags & USED) || p->track[i] == NONE ? 0 : &state.track[p->track[i]]; }

static void settings_to_notes(const Player *p, const Track *t)
{
	if (!t->notes) return;
	s32 volume = hold(level(p->volume) + level(t->volume) + level(t->expression), -32768, 0);
	s32 fader = hold(p->fader + t->fader_9, -32768, 32767);
	s32 pitch = (t->bend * t->bend_range * 64 >> 7) + t->pitch_9;
	s32 pan = t->pan;
	if (t->pan_range != 127) pan = (pan * t->pan_range + 64) >> 7;
	pan = hold(pan + t->pan_9, -128, 127);
	EACH_NOTE(c, t) {
		c->fader = fader;
		if (c->phase == RELEASE) continue;
		c->track_volume = volume;
		c->track_pitch = pitch;
		c->track_pan = pan;
		c->pan_range = t->pan_range;
		c->wobble = t->wobble;
	}
}

static void release(Channel *c)
{
	c->phase = RELEASE;
	c->priority = 1;  // whoever needs a channel takes this one first
}

static void release_notes(const Player *p, Track *t, int fast)
{
	settings_to_notes(p, t);
	EACH_NOTE(c, t) {
		if (fast) c->release = fall(127);
		release(c);
	}
}

static void let_go(Track *t)  // the notes fade out without the track
{
	Channel *c = IN_STATE(Channel, t->notes);
	t->notes = 0;
	while (c) {
		Channel *older = IN_STATE(Channel, c->older);
		c->track = c->older = 0;
		c = older;
	}
}

static void end_notes(const Player *p, Track *t, int fast)
{
	release_notes(p, t, fast);
	let_go(t);
}

void track_mute(Player *p, Track *t, u32 how)
{
	if (how > 3) return;
	if (how) t->flags |= MUTED;
	else t->flags &= ~MUTED;
	if (how >= 2) release_notes(p, t, how == 3);
	if (how == 3) let_go(t);
}

static int open_track(Player *p, u32 i)
{
	static const Track fresh = {
		.flags = USED | MONO | CONDITION, .pan_range = 127, .volume = 127, .expression = 127, .bend_range = 2,
		.attack = 255, .decay = 255, .sustain = 255, .release = 255, .priority = 64, .portamento_key = 60,
		.wobble = {.target = TO_PITCH, .speed = 16, .range = 1}, .channels = 0xFFFF
	};
	for (u32 n = 0; n < 32; n++) {
		if (state.track[n].flags & USED) continue;
		state.track[n] = fresh;
		p->track[i] = n;
		return 1;
	}
	return 0;
}

static void close_track(Player *p, u32 i)
{
	Track *t = track_of(p, i);
	if (!t) return;
	end_notes(p, t, 0);
	t->flags = 0;
	p->track[i] = NONE;
}

// ---- instruments. Files have an address table in the ARM9's copy, so that a bank finds its up to four wave archives
enum { DRUMS = 16, KEY_SPLIT = 17 };

// Where the 10 bytes are that describe how a program plays this key; 0: not at all
static u32 find_instrument(u32 bank, u32 program, u32 key, u32 *kind)
{
	if (!bank || program >= word(bank + 0x38)) return 0;
	u32 entry = word(bank + 0x3C + 4 * program), at = bank + (entry >> 8);
	*kind = entry & 0xFF;
	if (*kind == DRUMS) {  // first key, last key, then one for each
		u32 first = byte(at), last = byte(at + 1);
		if (key < first || key > last) return 0;
		at += 2 + 12 * (key - first);
	} else if (*kind == KEY_SPLIT) {  // the last keys of up to 8 regions, then one for each
		u32 i = 0;
		while (i < 8 && key > byte(at + i)) i++;
		if (i == 8) return 0;
		at += 8 + 12 * i;
	} else return at;
	*kind = byte(at);
	return at + 2;
}

static u32 find_sample(u32 bank, u32 archive, u32 number)  // 0: there is none
{
	if (archive > 3) return 0;
	u32 a = word(bank + 0x18 + 8 * archive);
	if (!a || number >= word(a + 0x38)) return 0;
	u32 at = word(a + 0x3C + 4 * number);
	return !at || at >= 0x02000000 ? at : a + at;
}

static Channel *begin_note(Player *p, Track *t, u32 key, u32 velocity, s32 length)
{
	u32 kind, at = find_instrument(p->bank, t->program, key, &kind);
	if (!at || kind < 1 || kind > 4) return 0;
	u32 first = half(at), second = half(at + 2);

	u32 allowed = (kind == 2 ? 0x3F00 : kind == 3 ? 0xC000 : 0xFFFF) & t->channels & ~reserved;
	if (!(t->flags & OWN_CHANNELS)) allowed &= ~reserved_for_own;
	Channel *c = channel_take(allowed, p->priority + t->priority);
	if (!c) return 0;

	c->kind = kind == 2 ? SQUARE : kind == 3 ? NOISE : SAMPLES;
	c->data = first;
	if (c->kind == SAMPLES) {
		u32 sample = kind == 1 ? find_sample(p->bank, second, first) : first | second << 16;
		if (!sample) { channel_free(c); return 0; }
		c->sample = AT(const Sample, sample);
		c->data = sample + sizeof(Sample);
	}
	c->key = key;
	c->velocity = velocity;
	c->left = length;
	c->root = byte(at + 4);
	c->own_pan = byte(at + 9) - 64;
	u32 rate = byte(at + 8);
	if (rate == 255) { rate = 0; c->left = -1; }
	channel_shape(c, byte(at + 5), byte(at + 6), byte(at + 7), rate);
	channel_begin(c, t);
	return c;
}

static void play(Player *p, Track *t, s32 key, u32 velocity, s32 length)
{
	key = hold(key + t->transpose, 0, 127);
	if (!(t->flags & MUTED) && !skipping) {
		Channel *c = IN_STATE(Channel, t->notes);
		if (t->flags & TIE && c) {
			c->key = key;
			c->velocity = velocity;
		} else c = begin_note(p, t, key, velocity, t->flags & TIE || length <= 0 ? -1 : length);
		if (c) {
			channel_shape(c, t->attack, t->decay, t->sustain, t->release);
			c->sweep = t->sweep + (t->flags & PORTAMENTO ? (t->portamento_key - key) * 64 : 0);
			c->sweep_at = 0;
			u32 time = t->portamento_time, far = c->sweep < 0 ? -c->sweep : c->sweep;
			c->sweep_end = time ? time * time * far >> 11 : length > 0 ? length : 0;
			c->flags = (c->flags & ~SWEEP_BY_TIME) | (time ? SWEEP_BY_TIME : 0);
		}
	}
	t->portamento_key = key;
	if (t->flags & MONO) {
		t->wait = length;
		if (!length) t->flags |= WAITS;
	}
}

// ---- events
enum { WRITTEN, RANDOM, FROM_VARIABLE };  // where an event's last argument comes from
enum { LONG = 0 };                        // its size in the file, else bytes

static s32 scaled(u32 random, s32 range) { return (s32)(random * range) >> 16; }

static s32 argument(Player *p, Track *t, u32 size, u32 source)
{
	if (source == RANDOM) {
		s32 low = next_half(t), high = next_half(t);
		return low + scaled(random_number(), high - low + 1);
	}
	if (source == FROM_VARIABLE) {
		u32 v = variable(p->number, next(t));
		return v ? (s16)REG16(v) : 0;
	}
	return size == LONG ? (s32)next_long(t) : size == 1 ? (s32)next(t) : next_half(t);
}

static s32 divide(s32 a, s32 b)  // towards 0
{
	u32 q = (u32)(a < 0 ? -a : a) / (u32)(b < 0 ? -b : b);
	return (a < 0) != (b < 0) ? -(s32)q : (s32)q;
}

static void calculate(Track *t, u32 event, u32 at, s32 v)
{
	if (!at) return;
	s32 old = (s16)REG16(at), result = old, is;
	switch (event) {
	case 0xB0: result = v; break;
	case 0xB1: result = old + v; break;
	case 0xB2: result = old - v; break;
	case 0xB3: result = old * v; break;
	case 0xB4: if (v) result = divide(old, v); break;
	case 0xB5: result = v < 0 ? old >> (v < -31 ? 31 : -v) : v > 31 ? 0 : (s32)((u32)old << v); break;
	case 0xB6:
		result = scaled(random_number(), (v < 0 ? -v : v) + 1);
		if (v < 0) result = -result;
		break;
	case 0xB8: is = old == v; goto compared;
	case 0xB9: is = old >= v; goto compared;
	case 0xBA: is = old > v; goto compared;
	case 0xBB: is = old <= v; goto compared;
	case 0xBC: is = old < v; goto compared;
	case 0xBD: is = old != v; goto compared;
	default: return;
	}
	REG16(at) = result;
	return;
compared:
	t->flags = is ? t->flags | CONDITION : t->flags & ~CONDITION;
}

static void set_flag(Track *t, u32 flag, u32 on) { t->flags = on & 1 ? t->flags | flag : t->flags & ~flag; }

static void set(Player *p, Track *t, u32 event, s32 v)
{
	switch (event) {
	case 0xC0: t->pan = (u8)v - 64; break;
	case 0xC1: t->volume = v; break;
	case 0xC2: p->volume = v; break;
	case 0xC3: t->transpose = v; break;
	case 0xC4: t->bend = v; break;
	case 0xC5: t->bend_range = v; break;
	case 0xC6: t->priority = v; break;
	case 0xC7: set_flag(t, MONO, v); break;
	case 0xC8: set_flag(t, TIE, v); end_notes(p, t, 0); break;
	case 0xC9: t->portamento_key = v + t->transpose; t->flags |= PORTAMENTO; break;
	case 0xCA: t->wobble.depth = v; break;
	case 0xCB: t->wobble.speed = v; break;
	case 0xCC: t->wobble.target = v; break;
	case 0xCD: t->wobble.range = v; break;
	case 0xCE: set_flag(t, PORTAMENTO, v); break;
	case 0xCF: t->portamento_time = v; break;
	case 0xD0: t->attack = v; break;
	case 0xD1: t->decay = v; break;
	case 0xD2: t->sustain = v; break;
	case 0xD3: t->release = v; break;
	case 0xD4:  // a loop begins
		if (t->levels == 3) break;
		t->loops[t->levels] = v;
		t->back[t->levels++] = t->at;
		break;
	case 0xD5: t->expression = v; break;
	case 0xD7: track_mute(p, t, (u8)v); break;
	case 0xE0: t->wobble.delay = v; break;
	case 0xE1: p->tempo = v; break;
	case 0xE3: t->sweep = v; break;
	}
}

static void go(Player *p, Track *t, u32 event, u32 n, u32 offset)
{
	Track *to;
	switch (event) {
	case 0x93:  // send another track there
		to = n < 16 ? track_of(p, n) : 0;
		if (!to || to == t) break;
		end_notes(p, to, 0);
		to->base = t->base;
		to->at = t->base + offset;
		break;
	case 0x95:  // call
		if (t->levels == 3) break;
		t->loops[t->levels] = 0;
		t->back[t->levels++] = t->at;
		// fall through
	case 0x94:
		t->at = t->base + offset;
	}
}

static int run_event(Player *p, Track *t)  // 0: the track is at its end
{
	u32 event = next(t), source = WRITTEN, n = 0;
	int act = 1;
	if (event == 0xA2) { act = t->flags & CONDITION; event = next(t); }
	if (event == 0xA0 || event == 0xA1) { source = event == 0xA0 ? RANDOM : FROM_VARIABLE; event = next(t); }

	s32 v = 0;
	if (event < 0x80) {
		n = next(t);
		v = argument(p, t, LONG, source);
		if (act) play(p, t, event, n, v);
		return 1;
	}
	switch (event >> 4) {
	case 0x8:
		v = argument(p, t, LONG, source);
		if (act && event == 0x80) t->wait = v;
		if (act && event == 0x81 && (u32)v < 0x10000) t->program = v;
		break;
	case 0x9:
		if (event < 0x93 || event > 0x95) break;
		if (event == 0x93) n = next(t);
		v = next_offset(t);
		if (act) go(p, t, event, n, v);
		break;
	case 0xB:
		n = next(t);
		v = argument(p, t, 2, source);
		if (act) calculate(t, event, variable(p->number, n), v);
		break;
	case 0xC: case 0xD: case 0xE:
		v = argument(p, t, event < 0xE0 ? 1 : 2, source);
		if (act) set(p, t, event, v);
		break;
	case 0xF:
		if (!act) break;
		if (event == 0xFF) return 0;
		if (event == 0xFD && t->levels) t->at = t->back[--t->levels];  // back from a call
		if (event == 0xFC && t->levels) {                              // round a loop once more; 0: for ever
			u8 *left = &t->loops[t->levels - 1];
			if (*left && !--*left) t->levels--;
			else t->at = t->back[t->levels - 1];
		}
	}
	return 1;
}

// A broken file may jump in a circle without a wait, and the main loop would never run again. Music needs up to 33 events
// in a step
#define MOST_EVENTS 1000

static int step_track(Player *p, Track *t)  // 0: at its end
{
	EACH_NOTE(c, t) {
		if (c->left > 0) c->left--;
		if (!(c->flags & SWEEP_BY_TIME) && c->sweep_at < c->sweep_end) c->sweep_at++;
	}
	if (t->flags & WAITS) {
		if (t->notes) return 1;
		t->flags &= ~WAITS;
	}
	if (t->wait > 0 && --t->wait > 0) return 1;
	for (u32 n = 0; n < MOST_EVENTS; n++) {
		if (!run_event(p, t)) return 0;
		if (t->wait > 0 || t->flags & WAITS) return 1;
	}
	return 0;
}

// ---- players
static void set_playing(Player *p, int on)
{
	if (!status) return;
	u32 bit = 1u << p->number, now = REG32(status + 4);
	REG32(status + 4) = on ? now | bit : now & ~bit;
}

static int step(Player *p)  // 0: no track is left
{
	int alive = 0;
	for (u32 i = 0; i < 16; i++) {
		Track *t = track_of(p, i);
		if (!t || !t->at) continue;
		if (step_track(p, t)) alive = 1;
		else close_track(p, i);
	}
	return alive;
}

static void run_steps(Player *p, u32 count)
{
	u32 done = 0;
	while (done < count && step(p)) done++;
	if (done && status) REG32(status + 0x40 + 0x24 * p->number) = REG32(status + 0x40 + 0x24 * p->number) + done;
	if (done < count) player_stop(p);
}

void player_prepare(u32 n, u32 sequence, u32 offset, u32 bank)
{
	Player *p = &state.player[n];
	if (p->flags & USED) player_stop(p);
	*p = (Player){.flags = USED, .number = (u8)n, .priority = 64, .volume = 127, .tempo = 120, .tempo_factor = 256, .tempo_count = 240, .bank = bank};
	for (u32 i = 0; i < 16; i++) p->track[i] = NONE;
	if (status) {
		for (u32 i = 0; i < 16; i++) REG16(variable(n, i)) = 0xFFFF;
		REG32(status + 0x40 + 0x24 * n) = 0;
	}

	if (!open_track(p, 0)) { p->flags = 0; return; }
	Track *t = track_of(p, 0);
	t->base = sequence;
	t->at = sequence + offset;
	if (byte(t->at) == 0xFE) {  // the other tracks; track 0 tells them where to begin
		u32 more = half(t->at + 1);
		t->at += 3;
		for (u32 i = 1; i < 16; i++) if (more >> i & 1) open_track(p, i);
	}
	set_playing(p, 1);
}

void player_stop(Player *p)
{
	for (u32 i = 0; i < 16; i++) close_track(p, i);
	p->flags = 0;
	set_playing(p, 0);
}

static void end_all_notes(Player *p)
{
	for (u32 i = 0; i < 16; i++) if (track_of(p, i)) end_notes(p, track_of(p, i), 1);
}

void player_pause(Player *p, u32 how)
{
	p->flags = how & 1 ? p->flags | PAUSED : p->flags & ~PAUSED;
	if (how) end_all_notes(p);
}

void player_skip(Player *p, u32 steps)
{
	end_all_notes(p);
	skipping = 1;
	run_steps(p, steps);
	skipping = 0;
}

void players_run(u32 period)
{
	u32 playing = 0;
	for (u32 n = 0; n < 16; n++) {
		Player *p = &state.player[n];
		if (!(p->flags & USED)) continue;
		if (period && (p->flags & (RUNNING | PAUSED)) == RUNNING) {
			u32 steps = 0;
			while (p->tempo_count >= 240) { p->tempo_count -= 240; steps++; }
			run_steps(p, steps);
			p->tempo_count += p->tempo * p->tempo_factor >> 8;
			if (!(p->flags & USED)) continue;
		}
		playing |= 1u << n;
		for (u32 i = 0; i < 16; i++) {
			Track *t = track_of(p, i);
			if (!t) continue;
			settings_to_notes(p, t);
			EACH_NOTE(c, t) if (!c->left) release(c);
		}
	}
	if (status) REG32(status + 4) = playing;
}
