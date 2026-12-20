#!/bin/bash
# 独立可观测 RT 构建，使用原 RT 工作树中的已打补丁源码，保留上轮产物。
set -euo pipefail
cd build
export PATH="$PWD/net/usr/bin:$PATH" ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
export KBUILD_BUILD_USER=lab KBUILD_BUILD_HOST=builder LC_ALL=C
tree=$PWD/next/trace
if ! test -e "$tree/.config"; then
  mkdir -p "$tree"
  (cd bsp && git ls-files -z --cached --others --exclude-standard | tar --null -T - -cf -) | tar -xf - -C "$tree"
  cp bsp/.config "$tree/.config"
fi
cd "$tree"
if ! grep -Fq 'vchan->extend_desc = NULL;' bsp/drivers/dma/sunxi-dma.c; then
    patch -p1 <../../../next/trace_dma.patch
fi
scripts/config -e CONFIG_EXPERT -e PREEMPT_RT -e RCU_EXPERT -e RCU_NOCB_CPU -d NO_HZ_IDLE -e NO_HZ_FULL -e FTRACE -e FUNCTION_TRACER -e DYNAMIC_FTRACE -e IRQSOFF_TRACER -e PREEMPT_TRACER -e SCHED_TRACER -e BLK_DEV_IO_TRACE -e KPROBES -e KPROBE_EVENTS -e EVENT_TRACING --set-str LOCALVERSION "-duck-trace"
make -s olddefconfig
grep '^CONFIG_PREEMPT_RT=y' .config
grep -E '^CONFIG_(FTRACE|FUNCTION_TRACER|IRQSOFF_TRACER|DYNAMIC_FTRACE|RCU_NOCB_CPU|KPROBE_EVENTS|BLK_DEV_IO_TRACE|NO_HZ_FULL)=' .config
make -s -j8 Image modules allwinner/sun60i-a733-orangepi-zero3w.dtb
