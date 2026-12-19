#!/bin/bash
# Orange Pi Zero 3W 台架。仅在本次命令运行期间设置 IRQ 亲和性与延迟要求。
set -eu
: "${SUDO_UID:?请以 sudo 启动此脚本}"
exec 8<>/dev/ttyS7
irq=$(awk '/uart-ng7$/ {sub(/:/, "", $1); print $1}' /proc/interrupts)
affinity=/proc/irq/$irq/smp_affinity_list
governor=/sys/devices/system/cpu/cpufreq/policy6/scaling_governor
old_cpu=$(cat "$affinity")
old_mode=$(cat "$governor")
trap 'echo "$old_mode" > "$governor"; echo "$old_cpu" > "$affinity"' EXIT
echo 7 > "$affinity"
echo performance > "$governor"
exec 9<>/dev/cpu_dma_latency
printf '\x14\0\0\0' >&9
# 只把串口测试程序放在 CPU6，使用原用户权限。
chrt -f 20 taskset -c 6 setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" --init-groups \
    python3 -B "$(dirname "$0")/uart7_bench.py" "$@" 8>&- 9>&-
