#!/bin/bash
# 开发机，使用用户现有 SSH 配置或 ssh-agent。只向试验目录同步指定产物。
set -euo pipefail
: "${BOARD:?set BOARD to user@board}"
mkdir -p build
case $1 in
 prepare)
   ssh "$BOARD" 'umask 077; mkdir -p /tmp/db-lab; cat /opt/linux-headers-current-sun60iw2_1.0.2_arm64.deb' >build/headers.deb
   ssh "$BOARD" 'cat /boot/config-$(uname -r)' >build/base.config
   (cd build; apt-get download libegl-dev libgles-dev libvulkan-dev libgl-dev libglx-dev libglvnd-dev; for x in *.deb; do dpkg-deb -x "$x" net; done)
   ./bsp.sh
   make cache-module KDIR="$PWD/build/headers/usr/src/linux-headers-6.6.98-sun60iw2"
   make -j4;;
 send)
   tar czf - *.py *.sh live/*.c live/*.h live/*.sh live/*.py live/*.patch next/nms.h next/gpu/{vkc.c,vkc.h,common.h,overlay.c,overlay.h} gpu.c vin.c render.c g2d.c vip.cpp ort.cpp infer.h build/sunxi-g2d.h \
     build/net/usr/include/{EGL,GLES3,KHR,vulkan,vk_video} cache/duck_cache.ko \
     build/{bench,period,store,tof,ipc,lab.bin,imu,ipc-driver/pdb_uart.ko,imx219.ko} \
     build/models/*.{in,ref,onnx,nb} build/{lenet,resnet50}.{nb,txt,dat} |
     ssh "$BOARD" 'cd /tmp/db-lab && tar xzf - && ./native.sh';;
 run)
   shift
   printf -v cmd '%q ' "$@"
   ssh -t "$BOARD" "cd /tmp/db-lab && sudo $cmd";;
 fetch)
   mkdir -p build/latest
   ssh "$BOARD" 'cd /tmp/db-lab && tar czf - data' |tar xzf - -C build/latest;;
 *) exit 2;;
esac
