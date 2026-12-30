// The DSi BIOS's SHA-1 functions, SWI 24h to 29h, as GBATEK describes them. DSi games check the tables of
// their file system with them.
typedef unsigned int  u32;
typedef unsigned char u8;

typedef struct sha1 {
	u32 h[5];
	u32 bits[2];   // length so far, low word first
	u8  part[64];  // a block that is not full yet
	u32 fill;      // bytes in it
	void (*blocks)(struct sha1 *, const u8 *, u32);  // whole blocks go through here; games may bring their own
} sha1;

static u32 rol(u32 v, int n) { return v << n | v >> (32 - n); }

static void blocks(sha1 *s, const u8 *p, u32 len)
{
	for (; len >= 64; len -= 64) {
		u32 w[16], a = s->h[0], b = s->h[1], c = s->h[2], d = s->h[3], e = s->h[4];
		for (int i = 0; i < 80; i++) {
			u32 v, f;
			if (i < 16) {
				v = (u32)p[0] << 24 | (u32)p[1] << 16 | (u32)p[2] << 8 | p[3];
				p += 4;
			} else v = rol(w[(i - 3) & 15] ^ w[(i - 8) & 15] ^ w[(i - 14) & 15] ^ w[i & 15], 1);
			w[i & 15] = v;
			if (i < 20) f = 0x5A827999 + (d ^ (b & (c ^ d)));
			else if (i < 40) f = 0x6ED9EBA1 + (b ^ c ^ d);
			else if (i < 60) f = 0x8F1BBCDC + ((b & c) | (d & (b | c)));
			else f = 0xCA62C1D6 + (b ^ c ^ d);
			f += e + rol(a, 5) + v;
			e = d; d = c; c = rol(b, 30); b = a; a = f;
		}
		s->h[0] += a; s->h[1] += b; s->h[2] += c; s->h[3] += d; s->h[4] += e;
	}
}

void sha1_init(sha1 *s)
{
	s->h[0] = 0x67452301; s->h[1] = 0xEFCDAB89; s->h[2] = 0x98BADCFE; s->h[3] = 0x10325476; s->h[4] = 0xC3D2E1F0;
	s->bits[0] = s->bits[1] = s->fill = 0;
	if (!s->blocks) s->blocks = blocks;
}

void sha1_update(sha1 *s, const u8 *p, u32 len)
{
	u32 low = s->bits[0] + (len << 3);
	s->bits[1] += (len >> 29) + (low < s->bits[0]);
	s->bits[0] = low;
	if (!s->fill && len >= 64) {
		u32 n = len & ~63u;
		s->blocks(s, p, n);
		p += n; len -= n;
	}
	while (len--) {
		s->part[s->fill++] = *p++;
		if (s->fill == 64) {
			s->blocks(s, s->part, 64);
			s->fill = 0;
			if (len >= 64) {
				u32 n = len & ~63u;
				s->blocks(s, p, n);
				p += n; len -= n;
			}
		}
	}
}

void sha1_finish(u8 *out, sha1 *s)
{
	u32 lo = s->bits[0], hi = s->bits[1];
	u8 n[8], b = 0x80;
	for (int i = 0; i < 4; i++) { n[i] = hi >> (24 - 8 * i); n[4 + i] = lo >> (24 - 8 * i); }
	do { sha1_update(s, &b, 1); b = 0; } while (s->fill != 56);
	sha1_update(s, n, 8);
	s->bits[0] = lo; s->bits[1] = hi;
	for (int i = 0; i < 20; i++) out[i] = s->h[i >> 2] >> (24 - 8 * (i & 3));
}

u32 sha1_hash(u8 *out, const u8 *p, u32 len)
{
	sha1 s;
	s.blocks = 0;
	sha1_init(&s);
	sha1_update(&s, p, len);
	sha1_finish(out, &s);
	return 1;
}

u32 sha1_equal(const u8 *a, const u8 *b)
{
	u32 diff = 0;
	if (!a || !b) return 0;
	for (int i = 0; i < 20; i++) diff |= a[i] ^ b[i];
	return !diff;
}

// as many bytes as asked for, made from the hash; its carry goes on when a byte becomes 1, as on a DSi
u32 sha1_stretch(u8 *out, u32 outlen, const u8 *p, u32 len)
{
	sha1 s;
	u8 one[20], two[20];
	if (!out) return 1;
	if (!p && len) return 0;
	s.blocks = 0;
	sha1_init(&s);
	sha1_update(&s, p, len);
	sha1_finish(one, &s);
	while (outlen) {
		int i = 19;
		do one[i]++; while (one[i] == 1 && --i >= 0);
		sha1_update(&s, one, 20);
		sha1_finish(two, &s);
		for (i = 0; i < 20 && outlen; i++, outlen--) *out++ = two[i];
	}
	return 1;
}
