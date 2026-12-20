#!/bin/bash
# 实测路径 /tmp/db-lab，作为临时服务运行。服务不随开机启动。
set -eu
./next/guard.sh
test ! -d next/data/"$1"
systemd-run --unit="duck-research-$1" --collect --working-directory=/tmp/db-lab \
 --property=LimitMEMLOCK=256M --property=LimitCORE=0 \
 /tmp/db-lab/next/run.sh "$@"
if [[ $6 = 1 ]]; then
systemd-run --unit="duck-research-$1-thermal" --collect --working-directory=/tmp/db-lab \
 /bin/bash -c 'python3 next/thermal.py "$1" >"next/data/$1.thermal.txt"' lab "$1"
fi
