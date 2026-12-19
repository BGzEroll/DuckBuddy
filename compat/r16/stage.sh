#!/bin/bash
set -eu
cd "$(dirname "$0")"
src=$1
pkg=$2
files=$pkg/files
lib=$files/usr/local/lib/duck-gateway
driver=../../code/orangepi/driver
kernel=6.6.98-sun60iw2
mkdir -p "$lib" "$files/etc/systemd/system" "$files/etc/tmpfiles.d" "$files/etc/apt/preferences.d"
install -m755 install.py "$pkg/"
install -Dm755 "$src/target/aarch64-unknown-linux-gnu/release/robotd" "$files/home/orangepi/robot/robotd-runtime/hd1910/robotd"
install -Dm644 "$3/libduckgateway.so" "$files/usr/lib/aarch64-linux-gnu/libduckgateway.so"
install -Dm644 "$driver/pdb_uart.ko" "$files/usr/lib/modules/$kernel/extra/pdb_uart.ko"
aarch64-linux-gnu-strip --strip-debug "$files/usr/lib/modules/$kernel/extra/pdb_uart.ko"
install -Dm644 "$driver/pdb-uart7.dtbo" "$files/boot/overlay-user/pdb-uart7.dtbo"
install -Dm755 ../../code/orangepi/tools/select-uart7 "$files/usr/local/sbin/select-uart7"
install -m644 "$driver/pdb-uart7.service" "$files/etc/systemd/system/"
install -Dm755 tools/duck-model "$files/usr/local/bin/duck-model"
install -m755 tools/duck-gateway "$files/usr/local/bin/"
install -m644 "$src"/{LICENSE,NOTICE,UPSTREAM-CHANGES.md,tools/bringup/agent.py,tools/servo/bam_record.py,tools/servo/latency_test.py} tools/*.py "$lib/"
cat >"$files/etc/tmpfiles.d/duck-gateway.conf" <<'CFG'
d /run/duck-gateway 0755 root root -
f /run/duck-gateway/transaction 0660 root dialout -
d /run/robotd 0755 orangepi orangepi -
CFG
cat >"$files/etc/apt/preferences.d/duck-gateway" <<'CFG'
Package: linux-image-*sun60iw2* linux-dtb-*sun60iw2* linux-u-boot-*zero3w*
Pin: version *
Pin-Priority: -1
CFG
cat >"$files/etc/duck-gateway-release" <<CFG
DuckBuddy r16 Gateway HD-1910 2S EXPERIMENTAL / 未经实机验证
Upstream https://github.com/Animan-AI/DuckBuddy 4f95c077e11874ee2eae00cbe75e12a69ad4b0d1
Gateway $(git rev-parse HEAD)
Modified robotd, parameters, hardware backend, bringup and diagnostic tools.
CFG
