#!/bin/sh
# Rebuilds the fixtures from abi.cpp with the ESP toolchains (any recent ones).
set -e
cd "$(dirname "$0")"
RISCV=$(find ~/.espressif/tools/riscv32-esp-elf -name riscv32-esp-elf-g++ | sort | tail -1)
XTENSA=$(find ~/.espressif/tools/xtensa-esp-elf -name xtensa-esp32s3-elf-g++ | sort | tail -1)
for variant in 0 1 2 3; do
	"$RISCV" -DVARIANT=$variant -g -O2 -fPIC -shared -nostdlib -fno-exceptions -fno-rtti -march=rv32imafc_zicsr_zifencei -mabi=ilp32f -o riscv32-v$variant.so abi.cpp
	"$XTENSA" -DVARIANT=$variant -g -O2 -fPIC -shared -nostdlib -fno-exceptions -fno-rtti -mlongcalls -o xtensa-v$variant.so abi.cpp
done
