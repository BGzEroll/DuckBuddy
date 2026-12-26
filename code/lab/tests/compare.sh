#!/bin/bash
# Short, single-variable comparisons. Run as root on an idle, supported board.
set -euo pipefail
cd "$(dirname "$0")"
out=$1
owner=$(stat -c %u fast.py)
group=$(stat -c %g fast.py)
install -d -m700 -o "$owner" -g "$group" "$out"
user=(setpriv --reuid "$owner" --regid "$group" --init-groups)
cpu=/sys/devices/system/cpu/cpufreq/policy6
idle=/sys/devices/system/cpu/cpu6/cpuidle/state2/disable
irq=$(awk '/4601000.dma-controller/ {sub(/:/,"",$1);print $1}' /proc/interrupts)
aff=/proc/irq/$irq/smp_affinity_list
oldaff=$(cat "$aff")
oldidle=$(cat "$idle")
max=$(cat "$cpu/scaling_max_freq")
min=$(cat "$cpu/scaling_min_freq")
restore() {
    echo "$min" >"$cpu/scaling_min_freq"
    echo "$max" >"$cpu/scaling_max_freq"
    echo "$oldidle" >"$idle"
    echo "$oldaff" >"$aff"
}
trap restore EXIT
trap 'exit 1' TERM INT
trial() {
    echo "$1" "$(cat "$aff" "$idle" "$cpu/scaling_min_freq" "$cpu/scaling_max_freq")"
    local name=$1
    shift
    "${user[@]}" python3 fast.py "$out/$name" 600 "$@"
    tail -1 "$out/$name.log"
}
trial dynamic
trial little --cpu 3
trial group --group 8
trial imu_first --imu-first
trial one --slow 1
trial two --slow 2
trial full --width 15 --hz 50
trial boundary110 --hz 110
trial boundary120 --hz 120
trial boundary130 --hz 130
echo 4 >"$aff"
trial irq4
echo "$oldaff" >"$aff"
echo 1 >"$idle"
trial shallow
echo "$oldidle" >"$idle"
echo 1404000 >"$cpu/scaling_max_freq"
echo 1404000 >"$cpu/scaling_min_freq"
trial fixed
restore
chrt -f 8 "${user[@]}" python3 fast.py "$out/fifo" 600
