// The DSi BIOS's RSA functions, SWI 20h to 23h, for the one file that needs them: the system font. Only Nintendo can
// sign one, so ours carries its signature unencrypted, as RFC 2313 lays it out: 00 01, at least eight FF, 00, data.
// That is taken as it is; an encrypted signature fails.
typedef unsigned int  u32;
typedef unsigned char u8;

static u32 data_at(const u8 *s)  // 0: not a plain signature
{
	u32 i = 2;
	if (s[0] || s[1] != 1) return 0;
	while (i < 127 && s[i] == 0xFF) i++;
	return i >= 10 && !s[i] ? i + 1 : 0;
}

static u32 give(u8 *to, const u8 *s, u32 i)
{
	if (!i) return 0;
	while (i < 128) *to++ = s[i++];
	return 1;
}

u32 rsa_init(u32 *heap, u32 start, u32 size)
{
	heap[0] = (start + 3) & ~3u;
	heap[1] = (start + size) & ~3u;
	heap[2] = heap[1] - heap[0];
	return 1;
}

// p: where to, signature, key
u32 rsa_open(u32 *heap, u8 *const *p, u32 *length)
{
	(void)heap;
	if (!give(p[0], p[1], data_at(p[1]) ? 1 : 0)) return 0;
	*length = 127;
	return 1;
}

u32 rsa_data(u32 *heap, u8 *to, const u8 *s) { (void)heap; return give(to, s, data_at(s)); }

// The data is a SHA-1 behind a header of five parts: 30h, 30h, 06h, 05h, 04h, each with its length. The last one is the hash
u32 rsa_sha1(u32 *heap, u8 *to, const u8 *s)
{
	u32 i = data_at(s);
	(void)heap;
	if (!i || i > 124 || s[i] != 0x30 || s[i + 2] != 0x30) return 0;
	i += 4;
	for (u32 tag = 6; tag >= 5; tag--) {
		if (i > 124 || s[i] != tag) return 0;
		i += 2 + s[i + 1];
	}
	return i == 106 && s[i] == 4 && s[i + 1] == 20 ? give(to, s, 108) : 0;
}
