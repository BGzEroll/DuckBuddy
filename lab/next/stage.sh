#!/bin/bash
# 从 lab/ 运行，先执行 deploy.sh prepare 和 send。
set -euo pipefail
./next/build.sh
./next/shaders.sh
make -s build/tof build/period build/store
tar cf - next/{*.py,*.sh,*.h,gpu} live/{*.c,*.h,*.sh,*.py} build/next/{pdb_uart.ko,serial,dvfs/duck_freq.ko,kernels,*.spv} build/{tof,period,store} \
    vin.c vip.cpp infer.h suite.py pcm.sh | ssh "$BOARD" '
    set -e
    cd /tmp/db-lab
    tar xf -
    mkdir -p next/data
    cp build/next/{pdb_uart.ko,serial,*.spv} next/
    cp -r build/next/kernels next/
    ./live/build.sh
    ./next/gpu/build.sh
    g++ -O3 vip.cpp -o build/vip -lNBGlinker -lVIPhal
'
