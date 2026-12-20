#!/bin/bash
# 在 /tmp/db-lab 以 root 运行。按组执行，避免把上次的数据当成本次结果。
set -eu
release=no
if ! test -d /sys/module/g2d_sunxi; then
    modprobe g2d_sunxi
    release=yes
fi
cleanup(){
    if [[ $release = yes ]]; then rmmod g2d_sunxi; fi
}
trap cleanup EXIT
case $1 in
    sweep) python3 -m live.bench;;
    little|full) ./pcm.sh python3 -m live.rig "$2" "$1";;
    policy)
        test ! -e /var/tmp/duck-lab-io
        python3 suite.py writecard 45 build/store
        trap 'rm /var/tmp/duck-lab-io; cleanup' EXIT
        ./pcm.sh python3 -m live.rig "$2" policy;;
    *) exit 2;;
esac
