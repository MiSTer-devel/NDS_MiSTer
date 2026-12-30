#!/usr/bin/env python3
"""Build our ARM7 program for DSi games: build.py OUTDIR   (needs clang and lld with ARM support)

Writes arm7.bin, all of the program, and an empty arm7i.bin in place of a DSi's second part.
"""
import glob, os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
C = ['-std=c11', '-mthumb', '-Os', '-ffreestanding', '-fno-builtin', '-fshort-wchar', '-ffunction-sections', '-fdata-sections',
	'-Wall', '-Wextra', '-I' + HERE + '/libc']


def build():
	with tempfile.TemporaryDirectory() as t:
		run = lambda *a: subprocess.run(a, check=True, stdout=subprocess.PIPE, text=True).stdout
		objects = []
		for s in sorted(glob.glob(HERE + '/*.[cs]') + glob.glob(HERE + '/*/*.c')):
			objects.append(f'{t}/{os.path.basename(s)}.o')
			run('clang', '--target=armv4t-none-eabi', *(C if s.endswith('.c') else []), '-c', s, '-o', objects[-1])
		run('ld.lld', '-T', HERE + '/dsi7.ld', '--gc-sections', '-e', 'start', *objects, '-o', t + '/elf')
		run('llvm-objcopy', '-O', 'binary', '-j', '.text', '-j', '.data', t + '/elf', t + '/bin')
		at = {l.split()[-1]: int(l.split()[0], 16) for l in run('llvm-nm', t + '/elf').splitlines()}
		return open(t + '/bin', 'rb').read(), at


if __name__ == '__main__':
	code, at = build()
	os.makedirs(sys.argv[1], exist_ok=True)
	open(sys.argv[1] + '/arm7.bin', 'wb').write(code)
	open(sys.argv[1] + '/arm7i.bin', 'wb').write(b'')
	print(f'arm7.bin {len(code)} bytes; work RAM {at["bss_end"] - 0x037F8000} of {at["stack_top"] - 0x1400 - 0x037F8000} bytes, '
		f'main RAM {at["main_ram_end"] - at["main_ram"]} bytes')
