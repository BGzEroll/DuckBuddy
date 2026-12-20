#!/bin/bash
set -euo pipefail
export RT_TREE=next/trace RT_OUT=next/rt-trace
cd build
export PATH="$PWD/net/usr/bin:/usr/sbin:$PATH" ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
export KBUILD_BUILD_USER=lab KBUILD_BUILD_HOST=builder LC_ALL=C
rt=$(cat "$RT_TREE/include/config/kernel.release")
mkdir -p "$RT_OUT" "stage/lib/modules/$rt/extra"
cp next/rt/{stock.ub,kernel.header,stock.cmd} "$RT_OUT/"
make -s -C "$RT_TREE" INSTALL_MOD_PATH="$PWD/stage" modules_install
gpu=$RT_TREE/bsp/modules/gpu
target="$gpu/img-bxm/linux/rogue_km/binary_sunxi_linux_nulldrmws_release"
mkdir -p "$target"
find "$target" -type l -lname '*/orange-pi-6.6-sun60iw2/*' -delete
make -s -j6 -C "$gpu" KERNEL_SRC="$PWD/$RT_TREE" LICHEE_PLATFORM=linux LICHEE_TOOLCHAIN_PATH=/usr/bin LICHEE_CROSS_COMPILER=aarch64-linux-gnu- build
cp "$target/target_aarch64/pvrsrvkm.ko" "stage/lib/modules/$rt/extra/"
cd ..
./next/rt_stage.sh
python3 next/boot_once.py
