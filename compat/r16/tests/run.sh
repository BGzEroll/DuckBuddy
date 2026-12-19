#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
src=$1
sim=$2
./library.sh "$sim" -DGW_DEVICE="\"$sim/device\"" -DGW_MARK="\"$sim/transaction\""
export PYTHONPATH="$src/tools/bringup:$PWD/tools" LD_LIBRARY_PATH="$sim"
python3 tests/simulator.py "$sim" "$src/target/debug/examples/robot_io"
