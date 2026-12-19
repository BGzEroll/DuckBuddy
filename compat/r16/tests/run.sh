#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
src=$1
sim=$2
opts=(-DGW_DEVICE="\"$sim/device\"" -DGW_MARK="\"$sim/transaction\"")
./library.sh "$sim" "${opts[@]}"
CXX=aarch64-linux-gnu-g++ ./library.sh "$sim/arm" "${opts[@]}"
export PYTHONPATH="$src/tools/bringup:$PWD/tools" LD_LIBRARY_PATH="$sim"
python3 tests/simulator.py "$sim" "$src/target/debug/examples/robot_io" \
    "$src/target/aarch64-unknown-linux-gnu/release/robotd" "$3"
