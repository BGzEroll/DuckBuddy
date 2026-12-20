#!/bin/bash
# 仅在开发机生成实验内核，禁止替换板上的唯一启动镜像。
set -eu
cd build
export ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
export PATH="$PWD/net/usr/bin:$PATH"
export KBUILD_BUILD_USER=lab KBUILD_BUILD_HOST=builder
test "$(git -C bsp rev-parse HEAD)" = 2ac08e8c7cdc28abbdc5c9a9dd812f887ae9c79f
if test "$(git -C bsp config core.sparseCheckout || :)" = true; then git -C bsp sparse-checkout disable; fi
if ! test -e rt.patch; then
 curl -fsSL https://cdn.kernel.org/pub/linux/kernel/projects/rt/6.6/older/patch-6.6.99-rt58.patch.xz | xz -dc >rt.patch
fi
echo 'ef964c9c5af33b7877771369b3ed0fea3da909ba4ae47257a958c3ca700bb0fa  rt.patch'|sha256sum -c -
if ! test -f bsp/localversion-rt; then
 git -C bsp apply --check ../rt.patch
 git -C bsp apply ../rt.patch
fi
export LC_ALL=C
cp base.config bsp/.config
bsp/scripts/config --file bsp/.config -d PREEMPT -e PREEMPT_RT -d DEBUG_INFO_DWARF_TOOLCHAIN_DEFAULT -e DEBUG_INFO_NONE --set-str LOCALVERSION "-duck-lab"
make -C bsp olddefconfig
grep '^CONFIG_PREEMPT_RT=y' bsp/.config
make -C bsp -j8 Image
