#!/usr/bin/env python3
"""Draw the system font for DSi games: build.py FONTS OUT.dat [SHEET.png]

A DSi has one font for all games, in the file TWLFontTable.dat. This makes a free one in the same format:
the same three sizes, 4 shades, all characters of the DSi's code pages.

FONTS is a folder with
  MPLUSRounded1c-Medium.ttf, ZenMaruGothic-Medium.ttf   github.com/google/fonts, ofl/mplusrounded1c and ofl/zenmarugothic
  mplus-bitmap-2.2.4/                                   the M+ bitmap fonts, Debian's xfonts-mplus_2.2.4.orig.tar.xz
Needs Pillow and fontTools. SHEET: a picture with samples of all three.
"""
import hashlib, os, re, struct, sys
from concurrent.futures import ProcessPoolExecutor
from fontTools.ttLib import TTFont
from PIL import Image, ImageDraw, ImageFont

FONTS = sys.argv[1]
BITMAPS = FONTS + '/mplus-bitmap-2.2.4'
OUTLINES = ['MPLUSRounded1c-Medium.ttf', 'ZenMaruGothic-Medium.ttf']  # the second for what the first lacks

# name, cell, baseline (rows above it), size for outlines, bitmap fonts
SIZES = [
	('TBF1_l.NFTR', 16, 21, 16, 16, None),
	('TBF1_m.NFTR', 12, 16, 12, 12, '12'),
	('TBF1_s.NFTR', 10, 12, 9, 10, '10'),
]


# ---- which characters
def characters():
	c = set()
	for page in ('latin1', 'cp1252', 'iso8859_7', 'cp1253', 'cp932'):
		c |= {bytes([b]).decode(page, 'ignore') for b in range(0x20, 0x100)}
	for a in [*range(0x81, 0xA0), *range(0xE0, 0xEB)]:
		c |= {bytes([a, b]).decode('cp932', 'ignore') for b in range(0x40, 0xFD)}
	c |= set(jis_codes())
	c = {ord(x) for x in c if len(x) == 1}
	return sorted({u for u in c if u >= 0x20 and not 0x7F <= u < 0xA0 and not 0xE000 <= u < 0xF900} | set(SYMBOLS))


def jis_codes():  # character: JIS X 0208 code
	r = {}
	for a in range(0x21, 0x75):
		for b in range(0x21, 0x7F):
			x = bytes([a | 0x80, b | 0x80]).decode('euc_jp', 'ignore')
			if x: r[x] = a << 8 | b
	# Windows has other characters for some of the same codes
	for w, j in zip('\u2225\uFF0D\uFF5E\uFFE0\uFFE1\uFFE2\u2015', '\u2016\u2212\u301C\u00A2\u00A3\u00AC\u2014'):
		if j in r: r.setdefault(w, r[j])
	return r


# ---- glyphs: (left space, width with space, picture as wide as the ink and as high as the cell, values 0 to 3)
def crop(im, x0, advance, keep=False):
	"""im: a picture with the character's origin at x0. keep: the space belongs to it, as with Japanese characters"""
	box = im.getbbox()
	if not box: return 0, advance, im.crop((0, 0, 0, im.height))
	left = box[0] - x0
	if left < 0: advance, left = (advance if keep else advance - left), 0
	return left, max(advance, left + box[2] - box[0]), im.crop((box[0], 0, box[2], im.height))


def bdf(lines):
	r, g = {}, None
	for l in lines:
		w = l.split()
		if not w: continue
		if w[0] == 'STARTCHAR': g = {}
		elif g is None: continue
		elif w[0] in ('ENCODING', 'DWIDTH', 'BBX'): g[w[0]] = [int(x) for x in w[1:]]
		elif w[0] == 'BITMAP': g['rows'] = []
		elif w[0] == 'ENDCHAR':
			if len(g) == 4 and len(g['rows']) == g['BBX'][1]: r[g['ENCODING'][0]] = g
			g = None
		elif 'rows' in g: g['rows'].append(int(w[0], 16) << 32 - 4 * len(w[0]))
	return r


def read(name): return open(f'{BITMAPS}/{name}', encoding='latin1').read().splitlines()


def half_width_kana(name):  # a context diff; its new halves hold these characters whole
	new, on = [], False
	for l in read(name):
		if l.startswith('--- '): on = True
		elif l.startswith('***'): on = False
		elif on: new.append(l[2:])
	return bdf(new)


class Drawer:
	def __init__(s, size):
		_, s.w, s.h, s.base, s.em, b = size
		s.outline = [ImageFont.truetype(f'{FONTS}/{f}', s.em, layout_engine=ImageFont.Layout.BASIC) for f in OUTLINES]
		s.has = [set(TTFont(f'{FONTS}/{f}').getBestCmap()) for f in OUTLINES]
		s.latin = bdf(read(f'fonts_e/mplus_h{b}r.bdf')) if b else {}
		s.kana = half_width_kana(f'fonts_j/mplus_h{b}r-jisx0201.diff') if b else {}
		s.japanese = bdf(read(f'fonts_j/mplus_j{b}r.bdf')) if b else {}
		s.jis = jis_codes()

	def bitmap(s, g, trim=False):
		w, h, x, y = g['BBX']
		im = Image.new('L', (3 * s.w, s.h)); p = im.load()
		for r, bits in enumerate(g['rows']):
			for i in range(w):
				if bits >> 31 - i & 1: p[s.w + x + i, s.base - y - h + r] = 3
		left, wide, im = crop(im, s.w, g['DWIDTH'][0])
		return (0, im.width + 1, im) if trim else (left, wide, im)

	def draw(s, u):
		c = chr(u)
		if u in SYMBOLS: return s.symbol(*SYMBOLS[u])
		if u in (0x20, 0xA0): return 0, round(s.em / 3), Image.new('L', (0, s.h))  # manuals line text up with spaces this wide
		if u < 0x100 and u in s.latin: return s.bitmap(s.latin[u])
		if 0xFF61 <= u < 0xFFA0 and u - 0xFEC0 in s.kana: return s.bitmap(s.kana[u - 0xFEC0])
		if s.japanese and c in s.jis:  # Greek, Cyrillic and Western quotes are as wide as they need
			return s.bitmap(s.japanese[s.jis[c]], 0x370 <= u < 0x460 or c in '‘’“”†‡′″¶§°´¨')
		return s.from_outline(u)

	def from_outline(s, u):
		k = 0 if u in s.has[0] else 1
		im = Image.new('L', (3 * s.w + 8, s.h))
		advance = round(s.outline[k].getlength(chr(u)))
		ImageDraw.Draw(im).text((s.w, s.base), chr(u), font=s.outline[k], fill=255, anchor='ls')
		left, wide, im = crop(im.point(lambda v: (v + 42) // 85), s.w, advance)
		if im.width > s.w:  # wider than a cell: a few signs such as the per mille
			im = im.resize((s.w, s.h), Image.Resampling.BOX); left = 0; wide = s.w
		return left, wide, im

	def symbol(s, kind, what=''):
		"""the console's own signs, drawn on the cell"""
		n = min(s.w, s.h - 1) - 1; im = Image.new('L', (s.w, s.h)); d = ImageDraw.Draw(im)
		top = s.base - n + (s.h - s.base) // 3; box = (0, top, n - 1, top + n - 1); mid = n // 2
		if kind == 'char': return s.draw(ord(what))
		if kind == 'key':  # a button with its letter cut out
			d.rounded_rectangle(box, radius=n // 3, fill=3)
			_, _, g = s.draw(ord(what)); ink = g.getbbox(); g = g.crop(ink)
			im.paste(0, ((n - g.width + 1) // 2, top + (n - g.height + 1) // 2), g.point(lambda v: 255 if v > 1 else 0))
		elif kind == 'pad':
			t = max(1, n // 6)
			d.rectangle((mid - t, top, mid + t, top + n - 1), fill=3); d.rectangle((0, top + mid - t, n - 1, top + mid + t), fill=3)
		elif kind in ('clock', 'face'):
			d.ellipse(box, outline=3)
			if kind == 'clock': d.line((mid, top + 2, mid, top + mid), fill=3); d.line((mid, top + mid, n - 3, top + mid), fill=3)
			else:
				e, y, m = max(2, n // 3 - 1), top + n // 3, top + n - 1 - n // 3
				for x in (e, n - 1 - e): d.line((x, y, x, y + n // 12), fill=3)
				if what == 'angry': d.point([(e - 1, y - 1), (n - e, y - 1)], fill=3)
				d.line((e + 1, m, n - 2 - e, m), fill=3)
				if what == 'happy': d.point([(e, m - 1), (n - 1 - e, m - 1)], fill=3)
				if what in ('angry', 'sad'): d.point([(e, m + 1), (n - 1 - e, m + 1)], fill=3)
		elif kind == 'sun':
			q = n // 4
			d.ellipse((q, top + q, n - 1 - q, top + n - 1 - q), fill=3)
			d.point([(mid, top), (mid, top + n - 1), (0, top + mid), (n - 1, top + mid), (1, top + 1), (n - 2, top + 1), (1, top + n - 2), (n - 2, top + n - 2)], fill=3)
		elif kind == 'cloud':
			d.ellipse((0, top + mid - 1, mid, top + n - 2), fill=3); d.ellipse((mid - 1, top + mid - 1, n - 1, top + n - 2), fill=3)
			d.ellipse((n // 4, top + 1, n - 1 - n // 4, top + mid + 2), fill=3)
		elif kind == 'umbrella':
			d.pieslice((0, top, n - 1, top + n - 1), 180, 360, fill=3)
			d.line((mid, top, mid, top + n - 2), fill=3); d.point([(mid + 1, top + n - 1), (mid + 2, top + n - 2)], fill=3)
		elif kind == 'snowman':
			q = n // 4
			d.ellipse((q, top, n - 1 - q, top + mid), outline=3); d.ellipse((1, top + mid, n - 2, top + n - 1), outline=3)
		elif kind == 'box':
			d.rectangle(box, outline=3)
			_, _, g = s.draw(ord(what)); g = g.crop(g.getbbox()); im.paste(g, ((n - g.width) // 2, top + (n - g.height + 1) // 2))
		elif kind == 'letter':
			b = (0, top + n // 6, n - 1, top + n - 1 - n // 6)
			d.rectangle(b, outline=3); d.line((0, b[1], mid, top + mid), fill=3); d.line((n - 1, b[1], n - 1 - mid, top + mid), fill=3)
		elif kind == 'phone':
			b = (n // 4, top, n - 1 - n // 4, top + n - 1)
			d.rectangle(b, outline=3); d.rectangle((b[0] + 2, top + 2, b[2] - 2, top + mid - 1), fill=3); d.point([(x, y) for x in range(b[0] + 2, b[2] - 1, 2) for y in range(top + mid + 1, top + n - 2, 2)], fill=3)
		left, wide, im = crop(im, 0, n + 1)
		return 0, im.width + 1, im


SYMBOLS = {0xE000 + i: x for i, x in enumerate([
	('key', 'A'), ('key', 'B'), ('key', 'X'), ('key', 'Y'), ('key', 'L'), ('key', 'R'), ('pad',), ('clock',),
	('face', 'happy'), ('face', 'angry'), ('face', 'sad'), ('face', ''), ('sun',), ('cloud',), ('umbrella',), ('snowman',),
	('box', '!'), ('box', '?'), ('letter',), ('phone',)])}
SYMBOLS |= {0xE015 + i: ('char', c) for i, c in enumerate('♠♦♥♣→←↑↓')}


# ---- the font file
def maps(codes):
	"""character maps: runs as "first tile", dense stretches as tables, the rest as a list of pairs"""
	tile = {u: i for i, u in enumerate(codes)}; parts = []; rest = []; i = 0
	while i < len(codes):
		j = i
		while j + 1 < len(codes) and codes[j + 1] - codes[j] <= 4: j += 1
		a, b = codes[i], codes[j]
		if b - a == j - i and j - i >= 8: parts.append((a, b, 0, struct.pack('<HH', i, 0)))
		elif j - i >= 24: parts.append((a, b, 1, b''.join(struct.pack('<H', tile.get(u, 0xFFFF)) for u in range(a, b + 1))))
		else: rest += codes[i:j + 1]
		i = j + 1
	parts.append((0, 0xFFFF, 2, struct.pack('<H', len(rest)) + b''.join(struct.pack('<HH', u, tile[u]) for u in rest)))
	return parts


def nftr(size):
	_, w, h, base, _, _ = size; s = Drawer(size); codes = characters()
	tiles, widths, most = bytearray(), bytearray(), 0
	for u in codes:
		left, wide, im = s.draw(u); assert im.width <= w and im.height == h, (hex(u), im.size)
		cell = Image.new('L', (w, h)); cell.paste(im, (0, 0)); v = 0
		for x in cell.tobytes(): v = v << 2 | x
		pad = -2 * w * h % 8; tiles += (v << pad).to_bytes((2 * w * h + pad) // 8, 'big')
		widths += bytes([left, im.width, wide]); most = max(most, wide)
	four = lambda b: bytes(b) + bytes(-len(b) % 4)
	chunk = lambda name, b: name + struct.pack('<I', 8 + len(four(b))) + four(b)
	glyphs = chunk(b'PLGC', struct.pack('<BBHbBBB', w, h, (2 * w * h + 7) // 8, base, most, 2, 0) + tiles)
	table = chunk(b'HDWC', struct.pack('<HHI', 0, len(codes) - 1, 0) + widths)
	at = 0x10 + 0x20; places = [at + 8, at + len(glyphs) + 8]; at += len(glyphs) + len(table)
	m = b''; parts = maps(codes)
	for k, (a, b, kind, data) in enumerate(parts):
		c = len(four(struct.pack('<HHII', a, b, kind, 0) + data)) + 8
		m += chunk(b'PAMC', struct.pack('<HHII', a, b, kind, at + len(m) + c + 8 if k + 1 < len(parts) else 0) + data)
	q = codes.index(ord('?'))
	info = chunk(b'FNIF', struct.pack('<BBHBBBB3I', 0, h, q, 0, w, w, 1, *places, at + 8) + bytes([h, most, base, 0]))
	body = info + glyphs + table + m
	return struct.pack('<4sHHIHH', b'RTFN', 0xFEFF, 0x0102, 16 + len(body), 16, 3 + len(parts)) + body


# ---- packing from the end to the start, so that a game can unpack it in place
def pack(d):
	r = d[::-1]; n = len(r); out = bytearray(); i = 0; cuts = []  # (packed, unpacked so far) after each step
	while i < n:
		flags = len(out); out.append(0)
		for bit in range(8):
			if i >= n: break
			size = 0; lo = max(0, i - 4098)
			while size < 18 and i + size < n:
				# sources may run into what is being written, but start at least 3 back
				p = r.rfind(r[i:i + max(size + 1, 3)], lo, i - 3 + max(size + 1, 3)) if i >= 3 else -1
				if p < 0: break
				size = max(size + 1, 3); at = p
			if size >= 3 and i + size <= n:
				out[flags] |= 0x80 >> bit; v = i - at - 3
				out += bytes([size - 3 << 4 | v >> 8, v & 255]); i += size
			else: out.append(r[i]); i += 1
			cuts.append((len(out), i))
	# The start stays unpacked where packing gains nothing more: else the unpacker would overwrite what it has yet to read
	p, i = min(cuts, key=lambda c: (c[0] - c[1], c[0]))
	head = d[:n - i]; body = bytes(out[:p])[::-1]
	pad = -(len(head) + p) % 4; foot = 8 + pad
	return head + body + b'\xFF' * pad + struct.pack('<II', foot + p | foot << 24, n - (len(head) + p + foot))


def unpack(d):  # as the games do it, in place
	back, more = struct.unpack('<II', d[-8:]); b = bytearray(d) + bytes(more)
	src = len(d); dst = src + more - 1; fin = src - (back & 0xFFFFFF); src -= (back >> 24) + 1
	while src > fin - 1:
		flags = b[src]; src -= 1
		for bit in range(8):
			if src < fin: break
			if flags & 0x80 >> bit:
				size = (b[src] >> 4) + 3; far = ((b[src] & 15) << 8 | b[src - 1]) + 3; src -= 2
				for _ in range(size): b[dst] = b[dst + far]; dst -= 1
			else: b[dst] = b[src]; dst -= 1; src -= 1
			assert dst >= src
	return bytes(b)


def make(size):
	f = nftr(size); p = pack(f)
	assert unpack(p) == f
	return size[0], f, p


def table(fonts):
	head = b''; at = 0xA0 + 0x40 * len(fonts); body = b''
	for name, f, p in fonts:
		head += struct.pack('<32s3I', name.encode(), len(p), at + len(body), len(f)) + hashlib.sha1(p).digest()
		body += p + bytes(-len(p) % 16)
	info = bytes.fromhex('00310708') + bytes([len(fonts)]) + bytes(7) + hashlib.sha1(head).digest()
	# nobody but Nintendo can sign this; the signature is the plain form, which our BIOS takes
	return b'\x00\x01' + b'\xFF' * 105 + b'\x00' + hashlib.sha1(info).digest() + info + head + body


# ---- a look at it, through the finished file
def sheet(fonts, path):
	lines = ['The quick brown fox jumps over the lazy dog. 0123456789', 'Touch START to begin! (Options) & "Éàüß" ‘’“” «¿¡» €…',
		'漢字とかなの表示。設定を変更しますか？「はい」', '驚鬱飜龍 ひらがなカタカナ ｶﾀｶﾅ ＡＢＣ αβγ Привет ①Ⅳ№', ''.join(map(chr, SYMBOLS))]
	im = Image.new('L', (480, sum(size[2] + 2 for size in SIZES) * len(lines))); y = 0
	for (_, f, _), (_, w, h, *_) in zip(fonts, SIZES):
		tile = {}; at = struct.unpack_from('<I', f, 0x28)[0] - 8; plgc, hdwc = struct.unpack_from('<II', f, 0x20); n = (2 * w * h + 7) // 8
		while at > 0:
			a, b, kind, on = struct.unpack_from('<HHII', f, at + 8)
			if kind == 0: tile |= {u: struct.unpack_from('<H', f, at + 20)[0] + u - a for u in range(a, b + 1)}
			elif kind == 1: tile |= {u: t for u in range(a, b + 1) if (t := struct.unpack_from('<H', f, at + 20 + 2 * (u - a))[0]) != 0xFFFF}
			else: tile |= dict(struct.unpack_from('<HH', f, at + 22 + 4 * k) for k in range(struct.unpack_from('<H', f, at + 20)[0]))
			at = on - 8
		for l in lines:
			x = 2
			for c in l:
				t = tile[ord(c)]; left, ink, wide = f[hdwc + 8 + 3 * t:hdwc + 11 + 3 * t]; v = int.from_bytes(f[plgc + 8 + n * t:plgc + 8 + n * (t + 1)], 'big')
				for k in range(w * h):
					s = v >> 8 * n - 2 - 2 * k & 3
					if s: im.putpixel((x + left + k % w, y + k // w), 85 * s)
				x += wide
			y += h + 2
	im.resize((im.width * 2, im.height * 2), 0).save(path)


if __name__ == '__main__':
	with ProcessPoolExecutor(3) as p: fonts = list(p.map(make, SIZES))
	d = table(fonts); assert len(d) <= 1 << 20, 'the ARM7 has 1 MiB for it'
	open(sys.argv[2], 'wb').write(d)
	print(len(d), 'bytes;', ', '.join(f'{n} {len(f)} to {len(p)}' for n, f, p in fonts), f'; {len(characters())} characters')
	if len(sys.argv) > 3: sheet(fonts, sys.argv[3])
