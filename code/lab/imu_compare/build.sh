#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
out=../build/imu_compare
pdb=../../pdb
mkdir -p "$out"
make -C "$pdb" build/pdb.elf
# Keep the normal UART, watchdog and IAP entry. Only the diagnostic payloads
# and build ID differ. The linker and production sources are never edited.
sed -e '/^using namespace direct;/a namespace imu { void diagnostic(uint8_t *); }' \
    -e '/case pdb_config: {/,/^  }/c\  case pdb_config: memset(p, 0, 28); return 28;' \
    -e '/case pdb_snapshot: {/,/^  }/c\  case pdb_snapshot: imu::diagnostic(p); return snapshot_size;' \
    "$pdb/app/main.cpp" >"$out/main.cpp"
sed 's/LONG(0)/LONG(0x41424131)/' "$pdb/build/pdb.elf.ld" >"$out/app.ld"
arm-none-eabi-g++ -mcpu=cortex-m0plus -mthumb -std=c++17 -Os -flto -Wall -Wextra \
  -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections \
  -I"$pdb/app" -I"$pdb/build/include" "$out/main.cpp" imu.cpp \
  --specs=nano.specs -nostartfiles -T"$out/app.ld" -Wl,--gc-sections -o "$out/compare.elf"
arm-none-eabi-objcopy -O binary "$out/compare.elf" "$out/compare.bin"
python3 "$pdb/tools/image.py" "$out/compare.bin"
