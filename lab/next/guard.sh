#!/bin/bash
# 仅在本机已安装 PDB 覆盖层、当前镜像的场景使用。
set -eu
case $(uname -r) in 6.6.98-sun60iw2|6.6.98-rt58-duck-lab+|6.6.98-rt58-duck-trace) ;; *) exit 1;; esac
test ! -e /run/duckbuddy-enable-motion
test ! -e /dev/ttyS7
test -c /dev/pdb-uart7
test "$(cat /sys/bus/platform/devices/7080000.uart/driver_override)" = pdb-uart7
test "$(cat /sys/module/pdb_uart/refcnt)" = 0
test "$(cat /sys/module/pdb_uart/parameters/offload)" = N
for unit in robotd-dev padd-dev lifed-dev; do
    grep -qx 'ConditionPathExists=/run/duckbuddy-enable-motion' "/home/orangepi/.config/systemd/user/$unit.service.d/no-motion-lab.conf"
    test "$(runuser -u orangepi -- env XDG_RUNTIME_DIR=/run/user/1000 systemctl --user show "$unit" -p ActiveState --value)" = inactive
done
if pgrep -x 'robotd|lifed|padd|test-io|async-io' || fuser /dev/pdb-uart7; then exit 1; fi
