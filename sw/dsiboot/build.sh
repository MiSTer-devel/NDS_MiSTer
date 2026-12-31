#!/bin/sh
# All that DSi games need at their start: dsi.bin (8 KiB at most; it runs in the ITCM, at 0x8000), the BIOSes in their
# DSi form (../bios), the ARM7 program (../dsi7) and the save states' program (../savestate). tools/sim/wram_mif.py then puts them into the core.
# Needs clang and lld with ARM support.
cd "$(dirname "$0")" || exit 1
o=$(mktemp -d); trap 'rm -rf "$o"' EXIT
t="--target=armv5te-none-eabi -mcpu=arm946e-s"
echo 'SECTIONS { . = 0x8000; .text : { *(.text.start) *(.text*) *(.rodata*) *(.data*) } .bss : { *(.bss*) } /DISCARD/ : { *(.ARM*) } }' > "$o/ld"
clang $t -c start.s -o "$o/start.o" &&
clang $t -marm -std=c11 -O2 -ffreestanding -fno-builtin -Wall -Wextra -c dsi.c -o "$o/dsi.o" &&
ld.lld -T "$o/ld" -e start "$o/start.o" "$o/dsi.o" -o "$o/elf" && llvm-objcopy -O binary -j .text "$o/elf" dsi.bin &&
test "$(wc -c < dsi.bin)" -le 8192 && wc -c dsi.bin &&
sh ../bios/build.sh . dsi && CDEF=-DDSI MAIN=0x1000000 bash ../savestate/build.sh "$o/ss" "$o/ss.bin" && head -c 10240 "$o/ss.bin" > ss.bin && python3 ../dsi7/build.py "$o" && cp "$o/arm7.bin" .
