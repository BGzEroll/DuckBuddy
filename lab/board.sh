#!/bin/bash
# 从板上实验目录运行。子命令只操作对应分组。
set -eu
mkdir -p data
release=no
if [[ $1 = media || $1 = mixed || $1 = policy ]] && ! test -d /sys/module/g2d_sunxi; then
    modprobe g2d_sunxi
    release=yes
    trap 'rmmod g2d_sunxi' EXIT
fi
case $1 in
 inventory)
    ./inventory.sh >data/inventory.txt
    ./resources.sh >data/resources.txt
    cat /sys/kernel/debug/dmaengine/summary >data/dma.txt
    insmod cache/duck_cache.ko
    rmmod duck_cache
    dmesg|grep 'duck-cache'|tail -32|sort -k3 >data/cache.txt;;
 timing|policy)
    test ! -e /var/tmp/duck-lab-io
    python3 suite.py storage 40 build/store
    trap 'rm -f /var/tmp/duck-lab-io; if [[ $release = yes ]]; then rmmod g2d_sunxi; fi' EXIT
    if [[ $1 = timing ]]; then
        python3 suite.py rt
        python3 io_compare.py
        python3 sd_repeat.py
        python3 suite.py loads idle2 io2
    else
        ./pcm.sh python3 mixed.py "$2" policy
    fi;;
 tof)
    for mode in "64 15 1 60" "16 60 1 180" "64 10 3 40" "16 30 3 120"; do
        timeout 20 build/tof $mode >"data/tof-${mode// /-}.csv"
    done;;
 inference)
    python3 inference.py
    python3 queue_test.py
    (cd build
     for m in lenet resnet50; do
        timeout 10 /opt/vpm_run/vpm_run -s "$m.txt" -l 6 -b 0 --show_top5 1 >"../data/$m.log"
     done)
    timeout 10 /opt/yolov5/yolov5 /opt/yolov5/model/yolov5.nb /opt/yolov5/input_data/dog.jpg >data/detect.log;;
 media|mixed)
    if [[ $1 = media ]]; then
        python3 suite.py render 10 build/render
        python3 suite.py gpu 15 build/gpu 40
        python3 suite.py g2d 10 build/g2d 100
        python3 codecs.py
        for fmt in avc hevc jpeg; do
            python3 suite.py drain-$fmt 14 python3 video.py "$fmt" 1280 720 30 120 0 0.15
        done
        python3 bandwidth.py
    else
        ./pcm.sh python3 mixed.py "$2" mixbase mixirq mixlittle mixfull sustain
    fi;;
 audio)
    ./pcm.sh python3 suite.py audio 22 bash audio.sh;;
 *) exit 2;;
esac
