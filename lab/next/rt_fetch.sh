#!/bin/bash
# 内核实验材料只保存在被忽略的开发机构建目录。
set -eu
umask 077
d=build/next/rt
mkdir -p "$d"
ssh "$BOARD" 'cat /boot/boot.cmd' >"$d/stock.cmd"
ssh "$BOARD" 'cat /boot/uInitrd' >"$d/stock.ub"
ssh "$BOARD" 'head -c64 /boot/uImage' >"$d/kernel.header"
ssh "$BOARD" 'cut -d " " -f1 /proc/modules |sort' >"$d/loaded.txt"
./next/rt_stage.sh
python3 next/boot_once.py
