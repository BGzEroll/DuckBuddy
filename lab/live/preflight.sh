#!/bin/bash
# 测试前检查作者镜像的已知入口。只打开本项目的独占 UART，未包含舵机命令。
set -eu
mkdir -p data
test ! -e /run/duckbuddy-enable-motion
test ! -e /dev/ttyS7
test "$(cat /sys/module/pdb_uart/refcnt)" = 0
for unit in robotd-dev lifed-dev padd-dev; do
    test -f "/home/orangepi/.config/systemd/user/$unit.service.d/no-motion-lab.conf"
    test "$(runuser -u orangepi -- env XDG_RUNTIME_DIR=/run/user/1000 systemctl --user show "$unit" -p ActiveState --value)" = inactive
done
build/imu 100 25 >data/check-imu.csv
timeout 10 build/tof 64 15 1 10 >data/check-tof.csv
timeout 10 build/vin 8 1920 1080 30 35 >data/check-vin.txt 2>data/check-vin.log
./pcm.sh env OPENBLAS_NUM_THREADS=1 timeout 9 python3 audio.py 256 >data/check-sound.txt 2>&1
