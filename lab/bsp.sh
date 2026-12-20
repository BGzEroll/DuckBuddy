#!/bin/bash
set -eu
base=$(realpath build)
bsp=$base/bsp
rev=2ac08e8c7cdc28abbdc5c9a9dd812f887ae9c79f
if ! test -d "$bsp/.git"; then
 git clone -q --depth=1 --filter=blob:none --sparse --branch orange-pi-6.6-sun60iw2 https://github.com/orangepi-xunlong/linux-orangepi "$bsp"
fi
if ! git -C "$bsp" cat-file -e "$rev"; then git -C "$bsp" fetch --depth=1 origin "$rev"; fi
git -C "$bsp" checkout --detach "$rev"
if test "$(git -C "$bsp" config core.sparseCheckout || :)" = true; then
 git -C "$bsp" sparse-checkout set bsp/include bsp/drivers/g2d bsp/drivers/vin bsp/drivers/uart arch/arm64/boot/dts/allwinner
fi
cp "$bsp/bsp/include/uapi/linux/sunxi-g2d.h" build/
kernel=$base/headers/usr/src/linux-headers-6.6.98-sun60iw2
if ! test -d "$kernel"; then
 echo 'b671774774da27e9fa5196d5351c18d3fa15633d3b95d72cb0da16684e3175c8  build/headers.deb'|sha256sum -c -
 dpkg-deb -x build/headers.deb build/headers
fi
make modules KDIR="$kernel"
mkdir -p build/testcam
cp -r "$bsp/bsp/drivers/vin" build/testcam/
dir=$base/testcam/vin/modules/sensor
echo 'obj-m := imx219.o' >"$dir/Makefile"
patch -d "$dir" -p1 <imx219.patch
make -C "$kernel" M="$dir" ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- EXTRA_CFLAGS="-I$bsp/bsp/include -I$bsp/bsp/include/uapi" modules
cp "$dir/imx219.ko" build/
