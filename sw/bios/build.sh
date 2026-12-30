#!/bin/sh
# The open BIOS for players without the DS's own: build.sh [OUTDIR] writes bios9.bin (4 KiB) and bios7.bin (16 KiB).
# "build.sh OUTDIR dsi" writes bios9i.bin and bios7i.bin for DSi games instead, with a DSi's function numbers, RSA and SHA-1.
# Needs clang and lld with ARM support.
out=$(cd "${1:-$(dirname "$0")}" && pwd) && cd "$(dirname "$0")" || exit 1
o=$(mktemp -d); trap 'rm -rf "$o"' EXIT
p=NTR; i=; [ "$2" = dsi ] && p=TWL i=i
one() {  # name, target, CPU, size    (the source adds the ARM9's address itself)
	clang --target=$2-none-eabi -mcpu=$3 -x assembler-with-cpp -DTARGET_ARM$1 -DPLATFORM_$p -c bios.s -o "$o/$1.o" &&
	{ [ -z "$i" ] || clang --target=armv4t-none-eabi -m$5 -Oz -fropi -ffreestanding -fno-builtin -c sha1.c -o "$o/sha$1.o" &&
		clang --target=armv4t-none-eabi -m$5 -Oz -fropi -ffreestanding -fno-builtin -c rsa.c -o "$o/rsa$1.o"; } &&
	echo "SECTIONS { . = 0; .text : { *(.text) *(.text.*) *(.rodata*) } /DISCARD/ : { *(.ARM*) } }" > "$o/$1.ld" && ld.lld -T "$o/$1.ld" -e 0 "$o/$1.o" ${i:+"$o/sha$1.o" "$o/rsa$1.o"} -o "$o/$1.elf" && llvm-objcopy -O binary -j .text "$o/$1.elf" "$o/$1.bin" &&
	python3 -c "import sys; b = open(sys.argv[1], 'rb').read(); n = int(sys.argv[3]); assert len(b) <= n; open(sys.argv[2], 'wb').write(b.ljust(n, b'\0'))" "$o/$1.bin" "$out/bios$1$i.bin" $4
}
one 9 armv5te arm946e-s 4096 thumb && one 7 armv4t arm7tdmi 16384 arm
