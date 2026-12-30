// The 16 channels of the sound chip: which one a note gets, how it sounds from round to round, and what is written to
// the chip. The ARM9 may also use channels directly; those have no note here.
#include "sound.h"

#define CONTROL(i)    REG32(CHIP(i))
#define VOLUME(i)     REG8(CHIP(i))
#define VOLUME16(i)   REG16(CHIP(i))
#define PAN(i)        REG8(CHIP(i) + 2)
#define START(i)      REG8(CHIP(i) + 3)
#define SOURCE(i)     REG32(CHIP(i) + 4)
#define TIMER(i)      REG16(CHIP(i) + 8)
#define LOOP_START(i) REG16(CHIP(i) + 0x0A)
#define LENGTH(i)     REG32(CHIP(i) + 0x0C)
#define ON            0x80000000

#define SILENT     (-723)          // 1/10 dB: the chip's volume is 0 from here on
#define BASE_TIMER 8006            // squares and noise: middle C

u32 reserved, reserved_for_own;

// ---- volume and pan as asked for, and what the ARM9 makes of them for all channels
static u8 asked_volume[16], asked_pan[16];
static s32 forced_pan = -1;
s32 wide;

static s32 pan_of(u32 i) { return forced_pan < 0 ? asked_pan[i] : forced_pan; }

static int can_widen(u32 i) { return i != 1 && i != 3; }  // those two may play what the capture units recorded

// Sounds far to one side get quieter, by up to a half
static u32 widened(u32 i)
{
	s32 p = pan_of(i), v = asked_volume[i];
	if (p < 24) return v * (wide * (p + 40) + (0x7FFF - wide) * 64) >> 21;
	if (p > 104) return v * (-wide * (p - 40) + (0x7FFF + wide) * 64) >> 21;
	return v;
}

static u32 volume_of(u32 i) { return wide > 0 && can_widen(i) ? widened(i) : asked_volume[i]; }

static void write_pan(u32 i)
{
	PAN(i) = pan_of(i);
	if (wide > 0 && can_widen(i)) VOLUME(i) = widened(i);
}

void chip_control(u32 i, u32 volume, u32 pan, u32 mode)
{
	asked_volume[i] = volume & 0x7F;
	asked_pan[i] = pan;
	CONTROL(i) = volume_of(i) | (volume & 0x300) | pan_of(i) << 16 | mode;
}

void chip_set_volume(u32 i, u32 volume)
{
	asked_volume[i] = volume & 0x7F;
	VOLUME16(i) = volume_of(i) | (volume & 0x300);
}

void chip_set_pan(u32 i, u32 pan)
{
	asked_pan[i] = pan;
	write_pan(i);
}

void chip_force_pan(s32 pan)
{
	forced_pan = pan;
	for (u32 i = 0; i < 16; i++) write_pan(i);
}

void chip_wide(u32 strength)
{
	wide = strength;
	for (u32 i = 0; i < 16; i++) if (can_widen(i)) VOLUME(i) = widened(i);
}

// ---- who has a channel
static void leave_track(Channel *c)
{
	Track *t = IN_STATE(Track, c->track);
	if (!t) return;
	u32 *link = &t->notes;
	while (*link && *link != ADDRESS(c)) link = &IN_STATE(Channel, *link)->older;
	if (*link) *link = c->older;
	c->track = c->older = 0;
}

void channel_free(Channel *c)
{
	leave_track(c);
	c->flags &= NEW_STOP;
	c->priority = 0;
}

void channel_silence(Channel *c)
{
	channel_free(c);
	c->flags = 0;
	CONTROL(c->number) = CONTROL(c->number) & ~ON;
}

static u32 loudness(const Channel *c)
{
	static const u8 divided_by[4] = {0, 1, 2, 4};
	return (c->volume & 0xFF) << 4 >> divided_by[c->volume >> 8 & 3];
}

// The least important, of these the quietest, of these the first in this order
Channel *channel_take(u32 allowed, u32 priority)
{
	static const u8 order[16] = {4, 5, 6, 7, 2, 0, 3, 1, 8, 9, 10, 11, 14, 12, 15, 13};
	Channel *best = 0;
	for (u32 k = 0; k < 16; k++) {
		Channel *c = &state.channel[order[k]];
		if (!(allowed >> order[k] & 1)) continue;
		if (!best || c->priority < best->priority || (c->priority == best->priority && loudness(c) < loudness(best))) best = c;
	}
	if (!best || best->priority > priority) return 0;
	channel_free(best);
	best->flags = NEW_STOP;  // also if it is silent already
	best->priority = priority;
	best->volume = 0x7F;      // or the next note of the same step would find it quiet and take it
	return best;
}

void channel_begin(Channel *c, Track *t)
{
	c->flags = (c->flags & NEW_STOP) | USED | FRESH;
	c->phase = ATTACK;
	c->envelope = SILENT * 128;
	c->wobble_waited = c->wobble_phase = 0;
	if (c->kind != SAMPLES) c->sample.timer = BASE_TIMER;
	c->track = ADDRESS(t);
	c->older = t->notes;
	t->notes = ADDRESS(c);
}

// ---- the envelope
static u32 rise(u32 rate)  // what is left of 256 parts after a period
{
	static const u8 fast[19] = {143, 137, 132, 127, 123, 116, 109, 100, 92, 84, 73, 63, 51, 38, 26, 14, 5, 1, 0};
	return rate < 109 ? 255 - rate : fast[(rate < 127 ? rate : 127) - 109];
}

u32 fall(u32 rate)  // in a period
{
	return rate < 50 ? 2 * rate + 1 : rate < 126 ? 7680 / (126 - rate) : rate == 126 ? 15360 : 65535;
}

void channel_shape(Channel *c, u32 attack, u32 decay, u32 sustain, u32 release)
{
	if (attack != 255) c->attack = rise(attack);
	if (decay != 255) c->decay = fall(decay);
	if (sustain != 255) c->sustain = sustain;
	if (release != 255) c->release = fall(release);
}

static void move_envelope(Channel *c)
{
	switch (c->phase) {
	case ATTACK:
		c->envelope = -(-c->envelope * c->attack >> 8);
		if (!c->envelope) c->phase = DECAY;
		break;
	case DECAY: {
		s32 end = level(c->sustain) * 128;
		c->envelope -= c->decay;
		if (c->envelope <= end) { c->envelope = end; c->phase = SUSTAIN; }
		break;
	}
	case RELEASE:
		c->envelope -= c->release;
	}
}

// ---- pitch
static s32 swept(Channel *c, u32 period)  // what is left of the sweep
{
	if (c->sweep_at >= c->sweep_end) return 0;
	// sweep * left / end. The product has up to 47 bits, the quotient 16
	u32 s = c->sweep < 0 ? -c->sweep : c->sweep, left = c->sweep_end - c->sweep_at, end = c->sweep_end, q = 0;
	u64 rest = 0;
	for (int i = 15; i >= 0; i--) {
		rest = rest * 2 + (s >> i & 1 ? left : 0);
		q *= 2;
		while (rest >= end) { rest -= end; q++; }
	}
	if (period && c->flags & SWEEP_BY_TIME) c->sweep_at++;
	return c->sweep < 0 ? -(s32)q : (s32)q;
}

static u32 timer_for(u32 base, s32 pitch)
{
	s32 step = -pitch, octave = 0;
	while (step < 0) { step += 768; octave--; }
	while (step >= 768) { step -= 768; octave++; }
	// base * (65536 + pitch_up) >> (16 - octave), without 64 bits: half of the product fits into 32
	if (octave > 15) return base ? 0xFFFF : 16;
	u32 half = (base << 15) + (base * pitch_up[step] >> 1), shift = 15 - octave;
	return hold(shift < 32 ? (half >> shift > 0xFFFF ? 0xFFFF : half >> shift) : 0, 16, 0xFFFF);
}

// ---- a round
static void change(Channel *c, u32 volume, u32 timer, u32 pan)
{
	if (c->volume != volume) { c->volume = volume; c->flags |= NEW_VOLUME; }
	if (c->timer != timer) { c->timer = timer; c->flags |= NEW_TIMER; }
	if (c->pan != pan) { c->pan = pan; c->flags |= NEW_PAN; }
}

static void run(Channel *c, u32 period)
{
	if (c->flags & FRESH) c->flags = (c->flags & ~FRESH) | NEW_START;
	else if (!(CONTROL(c->number) & ON)) {  // the sample has come to its end
		channel_free(c);
		c->volume = 0;
		return;
	}
	if (period) move_envelope(c);

	const Wobble *w = &c->wobble;
	s32 wobble = 0;
	if (c->wobble_waited >= w->delay) wobble = sine[c->wobble_phase >> 8] * w->depth * w->range;
	if (period) {
		if (c->wobble_waited < w->delay) c->wobble_waited++;
		else c->wobble_phase = (c->wobble_phase + w->speed * 64) & 0x7FFF;
	}

	s32 volume = level(c->velocity) + (c->envelope >> 7) + c->track_volume + c->fader;
	if (w->target == TO_VOLUME && volume > -32768) volume += wobble * 60 >> 14;
	if (c->phase == RELEASE && volume <= SILENT) {
		channel_free(c);
		c->flags = NEW_STOP;
		c->volume = 0;
		return;
	}
	volume = hold(volume, SILENT, 0);
	u32 divider = volume < -240 ? 3 : volume < -120 ? 2 : volume < -60 ? 1 : 0;

	s32 pitch = (c->key - c->root) * 64 + swept(c, period) + c->track_pitch;
	if (w->target == TO_PITCH) pitch += wobble * 64 >> 14;
	u32 timer = timer_for(c->sample.timer, pitch);
	if (c->kind == SQUARE) timer &= 0xFFFC;

	s32 pan = c->own_pan;
	if (w->target == TO_PAN) pan += wobble * 64 >> 14;
	if (c->pan_range != 127) pan = (pan * c->pan_range + 64) >> 7;
	change(c, chip_volume[volume - SILENT] | divider << 8, timer, hold(pan + c->track_pan + 64, 0, 127));
}

void channels_run(u32 period)
{
	for (u32 i = 0; i < 16; i++) if (state.channel[i].flags & USED) run(&state.channel[i], period);
}

// What the last round worked out. All new notes start together at the end
void channels_write(void)
{
	u32 starting = 0;
	for (u32 i = 0; i < 16; i++) {
		Channel *c = &state.channel[i];
		u32 what = c->flags;
		if (what & NEW_STOP) CONTROL(i) = CONTROL(i) & ~ON;
		if (what & NEW_START) {
			starting |= 1u << i;
			u32 mode = c->kind == SAMPLES ? (c->sample.format & 3) << 29 | (c->sample.loops ? 1 : 2) << 27
				: 3u << 29 | (c->kind == SQUARE ? (c->data & 7) << 24 : 0);
			chip_control(i, c->volume, c->pan, mode);
			TIMER(i) = -c->timer;
			if (c->kind == SAMPLES) {
				LOOP_START(i) = c->sample.loop_start;
				LENGTH(i) = c->sample.length;
				SOURCE(i) = c->data;
			}
		} else {
			if (what & NEW_TIMER) TIMER(i) = -c->timer;
			if (what & NEW_VOLUME) chip_set_volume(i, c->volume);
			if (what & NEW_PAN) chip_set_pan(i, c->pan);
		}
		c->flags = what & (USED | FRESH | SWEEP_BY_TIME);
	}
	EACH(i, 16, starting) START(i) |= 0x80;
}
