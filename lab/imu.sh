#!/bin/bash
set -eu
test ! -e /run/duckbuddy-enable-motion
test "$(cat /sys/module/pdb_uart/refcnt)" = 0
test ! -e /dev/ttyS7
for unit in robotd-dev lifed-dev padd-dev; do
 test -f "/home/orangepi/.config/systemd/user/$unit.service.d/no-motion-lab.conf"
done
m=/sys/module/pdb_uart/parameters/measure
old=$(cat "$m")
trap 'echo "$old" >"$m"' EXIT
echo Y >"$m"
build/imu 100 500 >data/imu-default.csv
taskset -c 7 chrt -f 50 build/imu 500 2000 >data/imu-fifo.csv
echo N >"$m"
taskset -c 7 chrt -f 50 build/imu 0 2000 >data/imu-fast.csv
