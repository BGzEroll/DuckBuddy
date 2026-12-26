#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
source ./env.sh
mkdir -p build/fixtures
bash ../../code/lab/tests/run.sh
tar xJf ../../docs/measurements/policy/raw.tar.xz -C build/fixtures
python3 check_records.py build/fixtures
export POLICY_SAMPLES="$PWD/build/fixtures/sync0/samples.jsonl:$PWD/build/fixtures/async1/samples.jsonl"
cargo test --release --locked
