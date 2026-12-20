#!/bin/bash
# 在首轮 Image、模块树及 DTB 基础上补齐镜像的板级模块。不改启动卡。
set -eu
cd build
export ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- LC_ALL=C KBUILD_BUILD_USER=lab KBUILD_BUILD_HOST=builder
export PATH="$PWD/net/usr/bin:/usr/sbin:$PATH"
tree=${RT_TREE:-bsp}
out=${RT_OUT:-next/rt}
extra=$out/extra
mkdir -p "$extra"
rt=$(cat "$tree/include/config/kernel.release")
dest=stage/lib/modules/$rt
mkdir -p "$dest/extra"
cp "$tree/drivers/hid/uhid.c" "$extra/"
cp ../../code/orangepi/driver/{pdb_uart.c,rt_core.h,uart_stats.h} "$extra"/
cp "$tree"/sound/soc/codecs/tlv320aic3x{.c,.h,-i2c.c} "$extra"/
cat >"$extra"/Makefile <<'MAKE'
obj-m := uhid.o pdb_uart.o snd-soc-tlv320aic3x.o snd-soc-tlv320aic3x-i2c.o
snd-soc-tlv320aic3x-objs := tlv320aic3x.o
snd-soc-tlv320aic3x-i2c-objs := tlv320aic3x-i2c.o
MAKE
if [[ "$tree" = next/trace ]]; then
    grep -Fq 'vchan->extend_desc = NULL;' "$tree/bsp/drivers/dma/sunxi-dma.c"
    echo 'CFLAGS_pdb_uart.o += -DDUCK_DMA_CLEARS_EXT' >>"$extra/Makefile"
fi
make -s -C "$tree" M="$PWD/$extra" -j4 modules
cp "$extra"/*.ko "$dest/extra/"
depmod -e -F "$tree/System.map" -b stage "$rt"
find "$dest" -name '*.ko' -exec modinfo -F vermagic {} + |sort|uniq -c
while read -r m;do
    modprobe -d "$PWD/stage" -S "$rt" --show-depends "$m" >/dev/null
    echo "dependency OK $m"
done <next/rt/loaded.txt
cd ..
python3 next/rt_pack.py
