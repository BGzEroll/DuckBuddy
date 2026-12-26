#!/bin/bash
# Single-board Release upgrade. Requires the 500k driver and a provisioned current APP.
set -euo pipefail
cd "$(dirname "$0")/../.."
board=${1:?usage: upgrade.sh user@board}
make -C code/pdb -j4 all
make -C code/orangepi CXX=aarch64-linux-gnu-g++ -j4
python3 code/maintenance/image.py code/pdb/build --verify
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cp code/maintenance/{image.py,pdbctl} code/protocol/layout.h code/pdb/build/pdb.bin \
   code/orangepi/tools/build/libpdb.so "$tmp/"
(cd "$tmp"; sha256sum image.py pdbctl layout.h pdb.bin libpdb.so >SHA256SUMS)
tar cf - -C "$tmp" . | ssh "$board" 'set -eu
umask 077
mkdir -p "$HOME/pdb-direct"
cd "$HOME/pdb-direct"
stage=$(mktemp -d ./upgrade.XXXXXXXX)
tar xf - -C "$stage"
(cd "$stage"; sha256sum -c --quiet SHA256SUMS)
test ! -e /run/duckbuddy-enable-motion
test ! -s /dev/shm/duck-policy.transaction
test ! -s /run/duck-gateway/transaction
test "$(cat /sys/module/pdb_uart/refcnt)" = 0
if pgrep -x robotd >/dev/null; then exit 1; fi
(cd "$stage"; ./pdbctl flash pdb.bin --json)
release=release-$(date +%s%N)
mv "$stage" "$release"
ln -s "$release" "$release.link"
mv -Tf "$release.link" active
'
