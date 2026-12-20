#!/bin/bash
# 仅供独立开发卡的 trace 版使用。输出到终端，后续只保留需要的时间戳。
set -eu
root=/sys/kernel/tracing
test -d "$root/instances"
dir="$root/instances/duck-latency-$$"
mkdir "$dir"
cleanup(){
    echo 0 >"$dir/tracing_on"
    echo 0 >"$dir/events/enable"
    rmdir "$dir"
}
trap cleanup EXIT
echo 0 >"$dir/tracing_on"
echo mono >"$dir/trace_clock"
echo 2048 >"$dir/buffer_size_kb"
for event in power/cpu_frequency power/cpu_idle irq/irq_handler_entry irq/irq_handler_exit block/block_rq_issue block/block_rq_complete sched/sched_switch; do
    echo 1 >"$dir/events/$event/enable"
done
echo 1 >"$dir/tracing_on"
"$@" >&2
echo 0 >"$dir/tracing_on"
cat "$dir/trace"
