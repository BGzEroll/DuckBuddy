#!/bin/bash
set -eu
cd build/bsp
export ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
export PATH="$PWD/../net/usr/bin:$PATH" KBUILD_BUILD_USER=lab KBUILD_BUILD_HOST=builder LC_ALL=C
make -j8 modules allwinner/sun60i-a733-orangepi-zero3w.dtb
mkdir -p ../extra-rt
cp drivers/hid/uhid.c ../../../code/orangepi/driver/{pdb_uart.c,rt_core.h,uart_stats.h} ../extra-rt/
echo 'obj-m := uhid.o pdb_uart.o' > ../extra-rt/Makefile
make M=$(realpath ../extra-rt) modules -j4
gpu=bsp/modules/gpu/img-bxm/linux/rogue_km
if grep -q '^\.SECONDARY:$' "$gpu/build/linux/kbuild/Makefile.template"; then git apply --unidiff-zero ../../pvr.patch; fi
# BSP 带有指向打包机的绝对链接，让 kbuild 在本地重新生成。
find "$gpu/binary_sunxi_linux_nulldrmws_release" -type l -lname '*/orange-pi-6.6-sun60iw2/*' -delete
make -j8 -C bsp/modules/gpu KERNEL_SRC="$PWD" LICHEE_PLATFORM=linux LICHEE_TOOLCHAIN_PATH=/usr/bin LICHEE_CROSS_COMPILER=aarch64-linux-gnu- build
