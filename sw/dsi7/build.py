#!/usr/bin/env python3
"""Build the ARM7 program for DSi games: build.py BASE.bin OUTDIR   (needs clang and lld with ARM support)

BASE.bin is the ARM7 program of a game for DS and DSi. Writes arm7.bin, the base with the changes below, and arm7i.bin,
our code, which stays at 0x02E80000.
"""
import glob, hashlib, os, struct, subprocess, sys, tempfile

BASE = 'fcb309ceb634dce22c7f0a406c9ff31654c39619'
RUN = 0x037F79BC          # run address of the part in work RAM, less its place in the file
HERE = os.path.dirname(os.path.abspath(__file__))

# place, what is there, what comes there: a word, the address of one of our functions, or ('bl', function)
CHANGES = [
	(0x037FDBD4, 0x02FFF000, 0x02FFC000),            # free memory ends below the game's header, as on a DSi
	(0x03808AA0, 0xEB000010, ('bl', 'enter_start')), # our start, not a wait for the hello of the GBA slot's driver
	(0x03808ADC, 0x03808C70, 'ctrdg_first'),         # answer that hello when it comes
]


def build(base):
	assert hashlib.sha1(base).hexdigest() == BASE, 'this is not the base program'
	need = [c[2][1] if isinstance(c[2], tuple) else c[2] for c in CHANGES if not isinstance(c[2], int)]
	with tempfile.TemporaryDirectory() as t:
		run = lambda *a: subprocess.run(a, check=True, stdout=subprocess.PIPE, text=True).stdout
		objects = []
		for s in glob.glob(HERE + '/*.[cs]') + glob.glob(HERE + '/libc/*.c') + glob.glob(HERE + '/fatfs/*.c'):
			objects.append(f'{t}/{os.path.basename(s)}.o')
			c = ['-mthumb', '-Os', '-ffreestanding', '-fno-builtin', '-fshort-wchar', '-ffunction-sections', '-fdata-sections', '-Wall',
				'-I' + HERE + '/libc'] if s.endswith('.c') else []
			run('clang', '--target=armv4t-none-eabi', *c, '-c', s, '-o', objects[-1])
		run('ld.lld', '-T', HERE + '/dsi7.ld', '--gc-sections', '-e', '0', *sum((['-u', n] for n in need), []), *objects, '-o', t + '/elf')
		run('llvm-objcopy', '-O', 'binary', t + '/elf', t + '/bin')
		names = {l.split()[-1]: int(l.split()[0], 16) for l in run('llvm-nm', t + '/elf').splitlines()}
		thumb = {l.split()[-1] for l in run('llvm-readelf', '-s', t + '/elf').splitlines() if ' FUNC ' in l and int(l.split()[1], 16) & 1}
		code = open(t + '/bin', 'rb').read()
	code += bytes(names['program_end'] - 0x02E80000 - len(code))
	out = bytearray(base)
	for at, old, new in CHANGES:
		o = at - RUN if at >= 0x03000000 else at - 0x02380000
		assert struct.unpack_from('<I', out, o)[0] == old, f'{at:08X} holds {struct.unpack_from("<I", out, o)[0]:08X}'
		if isinstance(new, tuple):
			assert new[1] not in thumb
			new = 0xEB000000 | (names[new[1]] - at - 8 >> 2 & 0xFFFFFF)
		elif isinstance(new, str):
			new = names[new] | (new in thumb)
		struct.pack_into('<I', out, o, new)
	return bytes(out), code


if __name__ == '__main__':
	a, i = build(open(sys.argv[1], 'rb').read())
	open(sys.argv[2] + '/arm7.bin', 'wb').write(a)
	open(sys.argv[2] + '/arm7i.bin', 'wb').write(i)
	print(f'arm7.bin {len(a)} bytes, arm7i.bin {len(i)} bytes')
