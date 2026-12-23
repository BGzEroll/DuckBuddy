#!/bin/bash
# Session-scoped latency profile, not a boot setting. No hardware transactions.
set -eu
irq=$(awk '/pdb-uart7$/ {sub(/:/,"",$1);print $1}' /proc/interrupts)
affinity=/proc/irq/$irq/smp_affinity_list
old=$(cat "$affinity")
cpu=/sys/devices/system/cpu/cpufreq
old0=$(cat "$cpu/policy0/scaling_max_freq")
old6=$(cat "$cpu/policy6/scaling_max_freq")
gov0=$(cat "$cpu/policy0/scaling_governor")
gov6=$(cat "$cpu/policy6/scaling_governor")
restore(){
    echo "$gov0" >"$cpu/policy0/scaling_governor"
    echo "$gov6" >"$cpu/policy6/scaling_governor"
    echo "$old0" >"$cpu/policy0/scaling_max_freq"
    echo "$old6" >"$cpu/policy6/scaling_max_freq"
    echo "$old" >"$affinity"
}
trap restore EXIT
trap 'exit 0' INT TERM
echo 4 >"$affinity"
for cluster in 0 6; do
    echo 1404000 >"$cpu/policy$cluster/scaling_max_freq"
    echo performance >"$cpu/policy$cluster/scaling_governor"
done
exec 9<>/dev/cpu_dma_latency
printf '\x14\0\0\0' >&9
echo ready
while sleep 2; do :; done
