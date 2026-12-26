#!/bin/bash
# The write-capable test harness is built only inside build/ and linked to a PTY.
set -euo pipefail
cd "$(dirname "$0")"
root=$(realpath ../..)
tmp=$(mktemp -d "$root/build/pty.XXXXXXXX")
trap 'rm -r -- "$tmp"' EXIT
git -C "$root" archive fcc349034959690be8b7df40f2d4dc25fd7da5e3 compat/r16 | tar xf - -C "$tmp"
git -C "$root" archive 53b70a8 code/orangepi/io code/protocol code/orangepi/e902/shared.h | tar xf - -C "$tmp"
ln -s "$root/资料" "$tmp/资料"
cd "$tmp/compat/r16"
./prepare.sh "$tmp/src"
mkdir "$tmp/sim"
# No fallback device even when a test is interrupted.
sed -i '/^#ifndef GW_DEVICE/,/^#endif/c\#ifndef GW_DEVICE\n#error PTY only\n#endif' gateway.cpp
./library.sh "$tmp/sim" "-DGW_DEVICE=\"$tmp/sim/device\"" "-DGW_MARK=\"$tmp/sim/transaction\""
export GATEWAY_LIB="$tmp/sim" LD_LIBRARY_PATH="$tmp/sim" PYTHONPATH="$tmp/src/tools/bringup:$PWD/tools"
export CARGO_TARGET_DIR="$root/build/bring/mock-target"
cargo build --manifest-path "$tmp/src/Cargo.toml" --locked -p duck-control --example robot_io
python3 tests/simulator.py "$tmp/sim" "$CARGO_TARGET_DIR/debug/examples/robot_io"
# Exercise the author's exact centre calibration algorithm in its in-memory
# UnloadedBus fixture (including forced bad EEPROM readback).
mkdir "$tmp/reference"
git -C "$root/资料/DuckBuddy" archive 4f95c077e11874ee2eae00cbe75e12a69ad4b0d1 tools/{bringup,joint_align} | tar xf - -C "$tmp/reference"
cd "$tmp/reference/tools/bringup"
PYTHONPATH='' "${PYTHON:-python3}" -m unittest -v test_zero_calibration
