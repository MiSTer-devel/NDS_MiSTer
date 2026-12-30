#pragma once
// The sound service (message 7). The ARM9 sends lists of commands; we play sequences and set up the chip's channels.
//
//   sound.c           messages, time, commands, alarms, what the ARM9 gets to read
//   sound_player.c    players and tracks: sequences become notes
//   sound_channel.c   notes become volume, pitch and pan of the chip's channels
//   sound_tables.c    made by sound_tables.py
//
// All of it runs in rounds, one every 5.2 ms (sound.c). Volume is counted in 1/10 dB, pitch in 1/64 key.
#include "system.h"

// Main RAM by address: the ARM9 and its files give addresses as numbers
#ifndef AT
#define AT(type, address) (*(type *)(address))
#endif

#define EACH(i, count, mask) for (u32 i = 0; i < (count); i++) if ((mask) >> i & 1)

// ---- the state. Its layout is fixed: the ARM9 writes into it (commands 6, 7) and gets copies of it (21h)
typedef struct {
	u8  target, speed, depth, range;
	u16 delay;  // periods
} Wobble;

typedef struct {  // what stands before the data of a sample
	u8  format, loops;
	u16 rate, timer, loop_start;
	u32 length;  // from there, words
} Sample;

enum { SAMPLES, SQUARE, NOISE };                  // Channel.kind
enum { ATTACK, DECAY, SUSTAIN, RELEASE };         // Channel.phase
enum { TO_PITCH, TO_VOLUME, TO_PAN };             // Wobble.target
enum { USED = 1, FRESH = 2, SWEEP_BY_TIME = 4,    // Channel.flags. FRESH: not yet through its first round
	NEW_START = 8, NEW_STOP = 0x10, NEW_TIMER = 0x20, NEW_VOLUME = 0x40, NEW_PAN = 0x80 };  // not yet in the chip

typedef struct {
	u8  number, kind, phase, flags;
	u8  pan_range, root;
	s16 fader;
	u8  key, velocity;
	s8  own_pan, track_pan;
	s16 track_volume, track_pitch;
	s32 envelope;             // 1/128 of 1/10 dB
	s32 sweep_at, sweep_end;  // steps, or periods with SWEEP_BY_TIME
	u8  attack, sustain;
	u16 decay, release;
	u8  priority, pan;
	u16 volume, timer;        // volume with divider, as in the chip
	Wobble wobble;
	u16 wobble_waited, wobble_phase;
	s16 sweep;
	s32 left;                 // steps; -1: endless
	Sample sample;
	u32 data;                 // address; SQUARE: duty
	u32 track, unused;        // address of the track that plays it, 0: none any more
	u32 older;                // address of the track's next older note
} Channel;

enum { RUNNING = 2, PAUSED = 4 };  // Player.flags, with USED

typedef struct {
	u8  flags, number, unused[2];
	u8  priority, volume;
	s16 fader;
	u8  track[16];            // which of the 32; NONE
	u16 tempo, tempo_factor, tempo_count, unused_2;
	u32 bank;
} Player;

enum { MONO = 2, MUTED = 4, TIE = 8, WAITS = 0x10, PORTAMENTO = 0x20, CONDITION = 0x40, OWN_CHANNELS = 0x80 };  // Track.flags, with USED
#define NONE 0xFF

typedef struct {
	u8  flags, pan_range;
	u16 program;
	u8  volume, expression;
	s8  bend;
	u8  bend_range;
	s8  pan, pan_9;           // _9: the ARM9's own setting, added
	s16 fader_9, pitch_9;
	u8  attack, decay, sustain, release;  // 255: the instrument's
	u8  priority;
	s8  transpose;
	u8  portamento_key, portamento_time;
	s16 sweep;
	Wobble wobble;
	u16 channels;
	s32 wait;
	u32 base, at;             // addresses; at 0: nothing to read yet
	u32 back[3];
	u8  loops[3], levels;
	u32 notes;                // address of the newest one's channel
} Track;

typedef struct {
	u8  running, id, waiting, unused;
	u32 delay[2], period[2], unused_2;
	u64 next;
	u32 unused_3[8];
} Alarm;

typedef struct {
	Channel channel[16];
	Player  player[16];
	Track   track[32];
	Alarm   alarm[8];
} State;

_Static_assert(sizeof(Channel) == 0x54 && sizeof(Player) == 0x24 && sizeof(Track) == 0x40 && sizeof(Alarm) == 0x40
	&& sizeof(State) == 0x1180, "the ARM9 knows this layout");

extern State state;

// The state holds addresses instead of pointers
#define ADDRESS(p) ((u32)(__SIZE_TYPE__)(p))
#define IN_STATE(type, address) ((address) ? (type *)((u8 *)&state + (u32)((address) - ADDRESS(&state))) : (type *)0)

// ---- sound.c
extern u32 status;               // address of the block the ARM9 reads, 0: none yet
u32  variable(u32 player, u32 n);  // address of a variable, 0: there is none. From 16 up all players share them
u32  random_number(void);        // 16 bits

// ---- sound_player.c
void player_prepare(u32 n, u32 sequence, u32 offset, u32 bank);
void player_stop(Player *p);
void player_pause(Player *p, u32 how);
void player_skip(Player *p, u32 steps);
void track_mute(Player *p, Track *t, u32 how);
Track *track_of(Player *p, u32 i);  // 0: closed
void players_run(u32 period);

// ---- sound_channel.c
extern u32 reserved, reserved_for_own;  // channels that no note may use; that only tracks with OWN_CHANNELS may use
extern s32 wide;                        // 0 to 7FFFh

Channel *channel_take(u32 allowed, u32 priority);  // 0: all are more important
void channel_begin(Channel *c, Track *t);          // the note, once it is filled in
void channel_free(Channel *c);
void channel_silence(Channel *c);                  // at once
void channel_shape(Channel *c, u32 attack, u32 decay, u32 sustain, u32 release);  // 255: as it is
u32  fall(u32 rate);
void channels_write(void);
void channels_run(u32 period);

void chip_control(u32 i, u32 volume, u32 pan, u32 mode);  // volume with divider; mode: bits 24 to 30
void chip_set_volume(u32 i, u32 volume);
void chip_set_pan(u32 i, u32 pan);
void chip_force_pan(s32 pan);                             // for all; negative: each its own again
void chip_wide(u32 strength);

#define CHIP(i) (0x04000400 + 16 * (i))  // +0 control, +4 source, +8 timer, +0Ah loop start, +0Ch length

// ---- sound_tables.c
extern const s16 decibels[128];
extern const u8  chip_volume[724];
extern const u16 pitch_up[768];
extern const s8  sine[128];

static inline s32 hold(s32 v, s32 low, s32 high) { return v < low ? low : v > high ? high : v; }
static inline s32 level(u32 v) { return decibels[v < 127 ? v : 127]; }  // no game goes beyond
