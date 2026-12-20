#!/bin/bash
# 替换只在运行时有效，未改动模块目录。
set -eu
./next/guard.sh
orig=/lib/modules/$(uname -r)/extra/pdb_uart.ko
test "$(modinfo -F vermagic "$orig")" = "$(modinfo -F vermagic next/pdb_uart.ko)"
test "$(cat /sys/module/pdb_uart/parameters/measure)" = N
restore(){
    if test -e /sys/module/pdb_uart; then rmmod pdb_uart; fi
    insmod "$orig"
    chgrp dialout /dev/pdb-uart7
    ./next/guard.sh
}
rmmod pdb_uart
trap restore EXIT
insmod next/pdb_uart.ko "rx_dma=$1" "trigger=$2" "probe_us=$3"
shift 3
chgrp dialout /dev/pdb-uart7
./next/guard.sh
"$@"
