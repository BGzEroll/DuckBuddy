#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
root=$(realpath ../..)
src=$root/build/bring/src
target=${1:-aarch64-unknown-linux-gnu}
cross=
if [[ $target = aarch64-unknown-linux-gnu ]]; then cross=aarch64-linux-gnu-; fi
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
export RO_LIB="$root/build/bring/$target"
mkdir -p "$RO_LIB"
cp build.rs "$src/robotd/"
cp monitor.rs ../policy/{gateway,travel,tilt,staged}.rs "$src/robotd/src/"
cd "$RO_LIB"
"${cross}g++" -std=c++17 -O2 -Wall -Werror -c "$root"/compat/policy/bridge.cpp "$root"/code/orangepi/io/{direct,hardware,periodic}.cpp
rm -f libreadonly.a
"${cross}ar" rcs libreadonly.a bridge.o direct.o hardware.o periodic.o
cd "$src"
cargo build --locked --release --target "$target" -p robotd
cp "target/$target/release/robotd" "$RO_LIB/robotd"
