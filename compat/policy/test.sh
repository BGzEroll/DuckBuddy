#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
source ./env.sh
mkdir -p build/fixtures
for test in guard_test mock frames faults periodic_test; do
    g++ -std=c++17 -O2 -Wall -Wextra -Werror "$test.cpp" ../legacy/orangepi/io/{uart,pdb,periodic}.cpp -o "build/$test"
    "build/$test" ../../docs/GATEWAY-legacy.md
done
tar xJf ../../docs/measurements/policy/raw.tar.xz -C build/fixtures
python3 check_records.py build/fixtures
export POLICY_SAMPLES="$PWD/build/fixtures/sync0/samples.jsonl:$PWD/build/fixtures/async1/samples.jsonl"
cargo test --release --locked
