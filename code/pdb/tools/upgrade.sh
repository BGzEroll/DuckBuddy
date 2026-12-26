#!/bin/bash
# make deploy prepares the APP and maintenance library.
set -euo pipefail
cd "$(dirname "$0")/../.."
board=${1:?set BOARD to the target SSH alias}
LC_ALL=C readelf -h orangepi/build/libpdb.so | grep -q "Machine:.*AArch64" || { echo "libpdb.so must be AArch64" >&2; exit 1; }
python3 pdb/tools/image.py pdb/build/pdb.bin
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cp pdb/tools/image.py orangepi/tools/pdbctl protocol/layout.h pdb/build/pdb.bin orangepi/build/libpdb.so "$tmp/"
(cd "$tmp"; sha256sum image.py pdbctl layout.h libpdb.so >SHA256SUMS; sha256sum pdb.bin >app.sha256)
tar cf - -C "$tmp" . | ssh "$board" 'set -eu
umask 077
mkdir -p ~/pdb-direct
cd ~/pdb-direct
exec 9>.deploy.lock
flock -n 9
test ! -e /run/duckbuddy-enable-motion
test ! -s /dev/shm/duck-policy.transaction
test ! -s /run/duck-gateway/transaction
test "$(cat /sys/module/pdb_uart/refcnt)" = 0
if pgrep -x robotd >/dev/null; then exit 1; fi
stage=$(mktemp -d ./upgrade.XXXXXXXX)
trap "rm -rf -- $stage" EXIT
tar xf - -C "$stage"
(cd "$stage"; sha256sum -c --quiet SHA256SUMS app.sha256; ./pdbctl flash pdb.bin --json)
# pdbctl has committed the verified image to its content-addressed store.
rm "$stage/pdb.bin" "$stage/app.sha256"
old=$(readlink active || true)
release=release-$(date +%s%N)
mv "$stage" "$release"
ln -s "$release" "$release.link"
mv -Tf "$release.link" active
if echo "$old" | grep -Eq "^release-[0-9]+$" && test "$old" != "$release" &&
   test -f "$old/SHA256SUMS" && (cd "$old"; sha256sum -c --quiet SHA256SUMS); then
    rm -f "$old"/pdbctl "$old"/image.py "$old"/layout.h "$old"/libpdb.so "$old"/pdb.bin "$old"/SHA256SUMS "$old"/__pycache__/image.*.pyc
    rmdir "$old"/__pycache__ "$old" 2>/dev/null || :
fi'
