#!/bin/bash
set -eu
dir=build/next/scp
mkdir -p "$dir"
rv=riscv64-unknown-elf
base=../code/orangepi/e902/firmware
flags=(-O3 -ffreestanding -nostdlib -fno-exceptions -fno-rtti -msmall-data-limit=0)
"$rv-g++" "${flags[@]}" -march=rv32emc_zicsr -mabi=ilp32e -T"$base/link.ld" "$base/start.S" next/scp/tick.cpp -lgcc -o "$dir/tick.elf"
"$rv-size" "$dir/tick.elf"
"$rv-objcopy" -O binary "$dir/tick.elf" "$dir/tick.bin"
"$rv-g++" "${flags[@]}" -march=rv32imc -mabi=ilp32 next/scp/{start.S,test.cpp} -lgcc -o "$dir/test.elf"
qemu-riscv32 "$dir/test.elf"
echo "RV32IMC user-mode test passed"
g++ -std=c++17 -O3 -pthread next/scp/test.cpp -o "$dir/test"
"$dir/test"
