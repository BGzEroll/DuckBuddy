#!/bin/bash
# 替换只在运行时有效，未改动模块目录。
set -eu
./next/guard.sh
orig=/lib/modules/$(uname -r)/extra/pdb_uart.ko
irq_path(){ awk '$NF=="pdb-uart7" {sub(":", "", $1); print "/proc/irq/"$1"/smp_affinity_list"}' /proc/interrupts; }
initial=$(cat "$(irq_path)")
test "$(modinfo -F vermagic "$orig")" = "$(modinfo -F vermagic next/pdb_uart.ko)"
test "$(cat /sys/module/pdb_uart/parameters/measure)" = N
restore(){
    if test -e /sys/module/pdb_uart; then rmmod pdb_uart; fi
    insmod "$orig"
    echo "$initial" >"$(irq_path)"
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
