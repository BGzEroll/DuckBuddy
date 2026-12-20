#!/bin/bash
# 在开发机运行。只接收单次会话，原始 iperf JSON 不保存地址。
set -eu
peer=${BOARD#*@}
host=$(ip -4 route get "$peer" | awk '{for(i=1;i<=NF;i++)if($i=="src"){print $(i+1);exit}}')
for dir in up down; do
 args=""
 if test "$dir" = down; then args=-R; fi
 timeout 20 iperf3 -s -1 -B "$host" -p 38658 >/dev/null &
 server=$!
 sleep .4
 ssh "$BOARD" "iperf3 -J -c $host -p 38658 -t 6 $args" | python3 -c '
import json,sys
d=json.load(sys.stdin)
print("second,bps")
for a in d["intervals"]: print(a["sum"]["end"],a["sum"]["bits_per_second"],sep=",")
print("# receiver_bps",d["end"]["sum_received"]["bits_per_second"],"retransmits",d["end"]["sum_sent"].get("retransmits"))
' > "data/tcp-$dir.csv"
 wait "$server"
done
