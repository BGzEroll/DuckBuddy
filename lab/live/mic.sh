#!/bin/bash
# 板上通过 ./pcm.sh ./live/mic.sh 执行。只调整 ADC 前级，退出时恢复左右原值。
set -eu
control='name=PGA Capture Volume'
old=$(amixer -c1 cget "$control" |sed -n 's/^  : values=//p')
test -n "$old"
trap 'amixer -c1 -q cset "$control" "$old"' EXIT
export OPENBLAS_NUM_THREADS=1
for value in 48 72; do
    amixer -c1 -q cset "$control" "$value,$value"
    { amixer -c1 sget PGA; timeout 10 python3 live/echo.py; } >data/echo-$value.txt 2>&1
done
