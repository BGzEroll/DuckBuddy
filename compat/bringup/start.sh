#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
sha256sum -c --quiet models.sha256
export ORT_DYLIB_PATH="$HOME/robot/onnxruntime-linux-aarch64-1.28.3/lib/libonnxruntime.so"
test -f "$ORT_DYLIB_PATH"
test ! -e /run/duckbuddy-enable-motion
test ! -s /dev/shm/duck-policy.transaction
test ! -s /run/duck-gateway/transaction
test "$(cat /sys/module/pdb_uart/refcnt)" = 0
umask 077
mkdir -p /tmp/duck-r16-ro
log=/tmp/duck-r16-ro/$(date +%s%N).jsonl
echo "read-only log: $log"
exec taskset -c 6 ./robotd --read-only --shadow --params current/robotd.toml --socket /tmp/robotd.sock --record "$log"
