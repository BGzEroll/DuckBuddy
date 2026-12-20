#!/bin/bash
# 只用于已验证的 PDB 覆盖层和 SCP SRAM 布局。现用固件和模块文件不替换。
set -eu
fw=/lib/firmware/duckbuddy-lab.bin
driver=/lib/modules/$(uname -r)/extra/pdb_uart.ko
test "$(uname -r)" = 6.6.98-sun60iw2
test ! -e "$fw"
test -c /dev/pdb-uart7
test "$(cat /sys/bus/platform/devices/7080000.uart/driver_override)" = pdb-uart7
test "$(cat /sys/module/pdb_uart/refcnt)" = 0
test "$(modinfo -F vermagic "$driver")" = "$(modinfo -F vermagic build/ipc-driver/pdb_uart.ko)"
test "$(cat /sys/class/thermal/thermal_zone*/temp|sort -nr|head -1)" -lt 63000
restore(){
 if test -e /sys/module/pdb_uart/parameters/offload && grep -q Y /sys/module/pdb_uart/parameters/offload; then rmmod pdb_uart; fi
 if ! test -d /sys/module/pdb_uart; then insmod "$driver"; fi
 chgrp dialout /dev/pdb-uart7
 rm -f "$fw"
 grep -E 'r-apbs1 |r-uart0 ' /sys/kernel/debug/clk/clk_summary
 grep pdb-uart7 /proc/interrupts
}
trap restore EXIT
install -m644 build/lab.bin "$fw"
rmmod pdb_uart
insmod build/ipc-driver/pdb_uart.ko offload=1
timeout 3 taskset -c 7 chrt -f 50 build/ipc >"data/ipc-$1.csv"
head -2 "data/ipc-$1.csv"
grep pdb-e902 /proc/interrupts
