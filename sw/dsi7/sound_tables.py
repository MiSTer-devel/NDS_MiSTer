#!/usr/bin/env python3
"""Write sound_tables.c, the tables of the sound service: sound_tables.py > sound_tables.c"""
from math import floor, log10, pi, sin


def nearest(x): return floor(x + .5)


def table(comment, kind, name, values, columns):
	print(f'\n// {comment}\nconst {kind} {name}[{len(values)}] = {{')
	for i in range(0, len(values), columns): print('\t' + ', '.join(map(str, values[i:i + columns])) + ',')
	print('};')


def volume(v):  # v: 1/10 dB, -723 to 0
	if v in (-1, -61, -121): return 126  # the chip's BIOS has these three one lower than the rule
	return min(127, nearest(128 * (16 if v < -240 else 4 if v < -120 else 2 if v < -60 else 1) * 10 ** (v / 200)))


print('// Made by sound_tables.py, don\'t edit\n#include "sound.h"')
table('0 to 127 as 1/10 dB', 's16', 'decibels', [-32768, -722] + [nearest(400 * log10(v / 127)) for v in range(2, 128)], 16)
table('-72.3 to 0 dB as the chip\'s volume, for the divider that belongs to it', 'u8', 'chip_volume', [volume(v) for v in range(-723, 1)], 24)
table('An octave in 768 steps: 65536 * (2^(i / 768) - 1)', 'u16', 'pitch_up', [nearest(65536 * 2 ** (i / 768)) - 65536 for i in range(768)], 16)
table('A full wave', 's8', 'sine', [nearest(127 * sin(2 * pi * i / 128)) if i <= 64 else -nearest(127 * sin(2 * pi * (i - 64) / 128)) for i in range(128)], 16)
