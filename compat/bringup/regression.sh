#!/bin/bash
# Offline only. No SSH, UART, kernel installation, or systemd calls.
set -euo pipefail
cd "$(dirname "$0")"
root=$(realpath ../..)
./prepare.sh
./build.sh
./stage.sh
./build.sh x86_64-unknown-linux-gnu
export RO_LIB="$root/build/bring/x86_64-unknown-linux-gnu"
(cd "$root/build/bring/src"; cargo test --release --locked -p robotd --bin robotd
 cargo test --release --locked -p duck-control -p robotd-params)
g++ -std=c++17 -O2 -Wall -Werror wire_test.cpp ../../code/orangepi/io/{uart,pdb}.cpp -pthread -lutil -o build/wire
g++ -std=c++17 -O2 -Wall -Werror ring_test.cpp -o build/ring
build/wire
build/ring
./simulate.sh 2>&1 | tee build/pty.log
python3 test_calibration.py build/pty.log
../policy/test.sh
if [[ -n ${ARM_ORT:-} ]]; then
    python3 build/stage/calibration_store.py init >/dev/null
    python3 fake_test.py build/stage qemu-aarch64 -L /usr/aarch64-linux-gnu -E "ORT_DYLIB_PATH=$ARM_ORT" ./robotd
fi
