#!/bin/bash
# build.sh [DIR] [OUT]: sw/cheats -> cheat.bin (cheat.s says where it lies). Needs clang and lld as sw/bios does
set -e; cd "$(dirname "$0")"; o=${1:-/tmp/cheat_build}; out=${2:-cheat.bin}; mkdir -p "$o"
export PATH=/opt/homebrew/opt/llvm@22/bin:/opt/homebrew/opt/lld@22/bin:$PATH
clang --target=armv4t-none-eabi -mcpu=arm7tdmi -c cheat.s -o "$o/cheat.o"
ld.lld -e cheat -T cheat.ld "$o/cheat.o" -o "$o/cheat.elf"
llvm-objcopy -O binary "$o/cheat.elf" "$out"; chmod -x "$out"
