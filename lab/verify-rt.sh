#!/bin/bash
set -euo pipefail
cd build
rt=$(cat bsp/include/config/kernel.release)
dtb=sun60i-a733-orangepi-zero3w.dtb
mkdir -p overlay stage/lib/modules/"$rt"/extra
ssh "$BOARD" 'cd /boot && tar cf - dtb/allwinner/sun60i-a733-orangepi-zero3w.dtb dtb/allwinner/overlay/sun60i-a733-{i2c2,uart7,microduck-aic3104}.dtbo overlay-user/pdb-uart7.dtbo'|tar xf - -C overlay
sha256sum bsp/{arch/arm64/boot/Image,arch/arm64/boot/dts/allwinner/$dtb,.config} rt.patch overlay/dtb/allwinner/$dtb overlay/{dtb/allwinner/overlay,overlay-user}/*.dtbo
for src in overlay/dtb/allwinner bsp/arch/arm64/boot/dts/allwinner; do
 merged=$src/merged-lab.dtb
 fdtoverlay -i "$src/$dtb" -o "$merged" overlay/dtb/allwinner/overlay/sun60i-a733-{i2c2,uart7,microduck-aic3104}.dtbo overlay/overlay-user/pdb-uart7.dtbo
 uart=$(fdtget "$merged" /__symbols__ uart7)
 echo "$src $uart $(fdtget "$merged" "$uart" status) $(fdtget "$merged" "$uart" dma-names) $(fdtget "$merged" "$uart" assigned-clock-rates)"
 dtc -q -s -I dtb -O dts "$merged" -o "$merged.dts"
done
make -s -C bsp ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- INSTALL_MOD_PATH="$PWD/stage" DEPMOD=/usr/sbin/depmod modules_install
cp extra-rt/*.ko bsp/bsp/modules/gpu/img-bxm/linux/rogue_km/binary_sunxi_linux_nulldrmws_release/target_aarch64/pvrsrvkm.ko stage/lib/modules/"$rt"/extra/
/usr/sbin/depmod -b stage -e -F bsp/System.map "$rt"
echo "release $rt"
find stage -name '*.ko'|wc -l
find stage -name '*.ko' -exec /usr/sbin/modinfo -F vermagic {} + |sort|uniq -c
