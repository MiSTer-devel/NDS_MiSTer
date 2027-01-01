// What the start of a DSi's download game needs beyond a DS game's: 16 MB of main RAM, the DSi's registers, the
// ARM9 program's second part, our ARM7 program (sw/dsi7), our BIOSes in their DSi form and a DSi's notes in RAM.
//
// When this runs, the boot program has loaded and decrypted both programs, read the user settings and set the
// clock. Main RAM still has a DS's 4 MB, where the header lies at 027FFE00. The ARM7 waits in the boot ROM.
typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
#define REG8(a)  (*(volatile u8 *)(a))
#define REG16(a) (*(volatile u16 *)(a))
#define REG32(a) (*(volatile u32 *)(a))

// The work RAM's window (nds_ss's save mode): BIOSes in use at 18000 and 1C000, what comes with the core at 40000
#define WINDOW   0x03800000u
#define PARTS    (WINDOW + 0x40000)       // tools/sim/wram_mif.py puts them there
#define BIOS9    (PARTS + 0x6000)
#define BIOS7    (PARTS + 0x7000)
#define ARM7     (PARTS + 0xB000)
#define ARM7_MAX 0xA800u
#define STATES   (PARTS + 0x15800)        // the save states' program for DSi games

#define ARM7_AT  0x02380000u              // the ARM7 program's place and entry in every one of these games
#define HEADER   0x02FFE000u

static void copy(u32 to, u32 from, u32 bytes) { for (u32 i = 0; i < bytes; i += 4) REG32(to + i) = REG32(from + i); }

static void clear(u32 at, u32 end)  // whole lines go out at once
{
	__asm__ volatile("mov r2, #0\n mov r3, #0\n mov r4, #0\n mov r5, #0\n"
		"1: cmp %0, %1\n stmialo %0!, {r2-r5}\n blo 1b" : "+r"(at) : "r"(end) : "r2", "r3", "r4", "r5", "cc", "memory");
}

static void card_read(u32 to, u32 from, u32 bytes)
{
	u32 end = from + ((bytes + 3) & ~3u);
	for (u32 at = from & ~0x1FFu; at < end;) {
		REG32(0x040001A8) = 0xB7 | at >> 24 << 8 | (at >> 16 & 255) << 16 | (at >> 8 & 255) << 24;
		REG32(0x040001AC) = at & 255;
		REG32(0x040001A4) = 0xA1000000;
		for (int i = 0; i < 128; i++, at += 4) {
			while (!(REG32(0x040001A4) >> 23 & 1)) ;
			u32 w = REG32(0x04100010);
			if (at >= from && at < end) REG32(to + at - from) = w;
		}
		while (REG32(0x040001A4) >> 31) ;
	}
}

// ---------------------------------------------------------------- AES, for the second part's encryption
static u8 sbox[256];
static u32 mix[256];                      // a byte through the S-box and the first column of MixColumns
static u32 round_key[44];                 // words with the first byte on top
static u32 ror(u32 x, int n) { return x >> n | x << (32 - n); }

static void aes_key(const u8 *key)        // 16 bytes, the last one first
{
	u8 p = 1, q = 1;
	do {                                  // p runs through all numbers, q is its inverse
		p ^= p << 1 ^ (p & 0x80 ? 0x1B : 0);
		q ^= q << 1; q ^= q << 2; q ^= q << 4;
		if (q & 0x80) q ^= 0x09;
		u32 b = q | q << 8;
		sbox[p] = (b ^ b >> 7 ^ b >> 6 ^ b >> 5 ^ b >> 4) ^ 0x63;
	} while (p != 1);
	sbox[0] = 0x63;
	for (int i = 0; i < 256; i++) {
		u32 s = sbox[i], d = s << 1 ^ (s & 0x80 ? 0x11B : 0);
		mix[i] = d << 24 | s << 16 | s << 8 | (d ^ s);
	}
	for (int i = 0; i < 4; i++) round_key[i] = key[15 - 4 * i] << 24 | key[14 - 4 * i] << 16 | key[13 - 4 * i] << 8 | key[12 - 4 * i];
	u32 c = 1;
	for (int i = 4; i < 44; i++) {
		u32 t = round_key[i - 1];
		if (i % 4 == 0) {
			t = sbox[t >> 16 & 255] << 24 | sbox[t >> 8 & 255] << 16 | sbox[t & 255] << 8 | sbox[t >> 24];
			t ^= c << 24;
			c = c << 1 ^ (c & 0x80 ? 0x11B : 0);
		}
		round_key[i] = round_key[i - 4] ^ t;
	}
}

static void aes(const u32 in[4], u32 out[4])
{
	const u32 *k = round_key;
	u32 s[4], t[4];
	for (int i = 0; i < 4; i++) s[i] = in[i] ^ *k++;
	for (int r = 1; r < 10; r++) {
		for (int i = 0; i < 4; i++)
			t[i] = mix[s[i] >> 24] ^ ror(mix[s[(i + 1) & 3] >> 16 & 255], 8) ^ ror(mix[s[(i + 2) & 3] >> 8 & 255], 16)
				^ ror(mix[s[(i + 3) & 3] & 255], 24) ^ *k++;
		for (int i = 0; i < 4; i++) s[i] = t[i];
	}
	for (int i = 0; i < 4; i++)
		out[i] = (sbox[s[i] >> 24] << 24 | sbox[s[(i + 1) & 3] >> 16 & 255] << 16 | sbox[s[(i + 2) & 3] >> 8 & 255] << 8
			| sbox[s[(i + 3) & 3] & 255]) ^ *k++;
}

// The DSi's engine counts and works with the lowest byte first, so all 16-byte numbers are the wrong way round for
// AES: word 0 of a number in memory is the last word here
static void decrypt(u32 at, u32 bytes, const u32 iv[4])
{
	u32 n[4] = {iv[3], iv[2], iv[1], iv[0]}, pad[4];
	for (; bytes >= 4; at += 16) {
		aes(n, pad);
		for (int i = 0; i < 4 && bytes >= 4; i++, bytes -= 4) REG32(at + 4 * i) ^= pad[3 - i];
		for (int i = 3; i >= 0 && !++n[i]; i--) ;
	}
}

static void second_part(const u32 *h)     // of the ARM9 program
{
	card_read(h[0x1C8 / 4], h[0x1C0 / 4], h[0x1CC / 4]);
	u32 from = h[0x220 / 4], bytes = h[0x224 / 4];
	if (!(h[0x1C / 4] & 2) || !bytes) return;

	u32 key[4];
	if (h[0x1C / 4] & 4 || h[0x1BC / 4] >> 31)      // a developer's file
		for (int i = 0; i < 4; i++) key[i] = h[i];
	else {
		static const u32 text[2] = {0x746E694E, 0x6F646E65}, add[4] = {0x1A4F3E79, 0x2A680F5F, 0x29590258, 0xFFFEFB4E};
		u32 g = h[3], x[4] = {text[0], text[1], g, __builtin_bswap32(g)}, sum[4], carry = 0;
		for (int i = 0; i < 4; i++) {
			unsigned long long v = (unsigned long long)(x[i] ^ h[0x350 / 4 + i]) + add[i] + carry;
			sum[i] = v;
			carry = v >> 32;
		}
		for (int i = 0; i < 4; i++) key[i] = sum[(i + 3) & 3] << 10 | sum[(i + 2) & 3] >> 22;    // 42 bits to the left
	}
	aes_key((const u8 *)key);
	// the area is a piece of the file, in one of the ARM9 program's parts
	for (int i = 0; i < 2; i++) {
		const u32 *p = h + (i ? 0x20 : 0x1C0) / 4;
		u32 at = from - p[0];
		if (at < p[3]) decrypt(p[2] + at, bytes < p[3] - at ? bytes : p[3] - at, h + 0x300 / 4);
	}
}

u32 dsi_start(void)
{
	u32 boot = REG32(0x04000F00), dirty = REG32(0x04000F18) & 1, id = REG32(0x027FFC00), settings[28];
	for (int i = 0; i < 28; i++) settings[i] = REG32(0x027FFC80 + 4 * i);
	clear(0x027FF800, 0x02800000);
	REG32(0x04000F00) = boot | 0x201;                // 16 MB of main RAM; the card in its plain mode
	REG16(0x04000204) &= ~0x800;                     // it is the ARM9's
	REG8(0x04000F1C) = 8;                            // the window
	if (dirty) { clear(0x02400000, 0x03000000); clear(0x03700000, 0x03780000); }

	const u32 *h = (const u32 *)HEADER;
	card_read(HEADER, 0, 0x1000);
	second_part(h);

	u32 end = h[0x38 / 4] + h[0x3C / 4];              // the game's own ARM7 program lies there
	copy(ARM7_AT, ARM7, ARM7_MAX);
	if (end > ARM7_AT + ARM7_MAX && end < ARM7_AT + 0x80000) clear(ARM7_AT + ARM7_MAX, end + 15);
	copy(WINDOW + 0x1C000, BIOS9, 0x1000);
	copy(WINDOW + 0x18000, BIOS7, 0x4000);
	copy(WINDOW + 0x24000, STATES, 0x2800);          // in the DS's place; a reset brings that one back

	// ---- the switches of a DSi's parts, the work RAM's banks, no DMA, a camera that sees black
	for (u32 r = 0x04004000; r < 0x04004220; r += 4) REG32(r) = 0;
	REG32(0x04004204) = 0x80008000;
	REG32(0x04004000) = 1;
	REG32(0x04004004) = 0x187;
	REG32(0x04004008) = 0x8307F100;
	REG32(0x04004040) = 0x8D898581;
	REG32(0x04004044) = REG32(0x0400404C) = 0x8C888480;
	REG32(0x04004048) = REG32(0x04004050) = 0x9C989490;
	REG32(0x04004058) = 0x07C03740;
	REG32(0x0400405C) = 0x07403700;
	REG32(0x04004060) = 0xF;

	// ---- what a game finds in RAM
	copy(0x02FFC000, HEADER, 0x1000);
	copy(0x02FFFA80, HEADER, 0x160);
	copy(0x02FFFE00, HEADER, 0x160);
	REG32(0x02FFFC00) = id;
	REG16(0x02FFFC40) = 1;
	for (int i = 0; i < 28; i++) REG32(0x02FFFC80 + 4 * i) = settings[i];
	REG16(0x02FFFDFA) = 0x0180;

	REG8(0x04000F1C) = 0;
	REG16(0x04000204) |= 0x800;
	REG32(0x04000F00) = boot | 0x200;
	REG32(0x027FFE34) = ARM7_AT;                     // where the ARM7's half of the boot program looks for its entry
	return 0x02FFFE00;
}
