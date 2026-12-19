#!/bin/bash
# Orange Pi Zero 3W 台架。仅在本次命令运行期间设置 IRQ 亲和性与延迟要求。
set -eu
: "${SUDO_UID:?请以 sudo 启动此脚本}"
irq=$(awk '/pdb-uart7$|pdb-e902$/ {sub(/:/, "", $1); print $1}' /proc/interrupts)
affinity=/proc/irq/$irq/smp_affinity_list
governor=/sys/devices/system/cpu/cpufreq/policy6/scaling_governor
old_cpu=$(cat "$affinity")
old_mode=$(cat "$governor")
trap 'echo "$old_mode" > "$governor"; echo "$old_cpu" > "$affinity"' EXIT
echo 7 > "$affinity"
echo performance > "$governor"
exec 9<>/dev/cpu_dma_latency
printf '\x14\0\0\0' >&9
cd "$(dirname "$0")"
if [ "${1:-}" = e902 ]; then
    chrt -f 15 taskset -c 6 ./build/async-io "$@"
elif [ "${1:-}" = arm ]; then
    chrt -f 15 taskset -c 6 setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" --init-groups ./build/async-io "$@" 9>&-
else
    chrt -f 15 taskset -c 6 setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" --init-groups ./build/test-io "$@" 9>&-
fi
