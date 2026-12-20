#!/bin/bash
# 只采集板级信息，排除网络标识、命令行、环境变量和 DT 中的序列号。
set -eu
echo "=== BSP ==="
uname -srvmo
grep -E '^(BOARD|BRANCH|VERSION|LINUXFAMILY)' /etc/orangepi-release
grep -E '^PRETTY' /etc/os-release
tr '\0' ' ' </proc/device-tree/compatible; echo
grep -E '^(overlay|user_overlays)' /boot/orangepiEnv.txt
sha256sum /opt/linux-headers-* /lib/modules/$(uname -r)/extra/pdb_uart.ko /lib/firmware/duckbuddy* /usr/lib/libVIPhal.so /opt/yolov5/model/*.nb /opt/vpm_run/*.nb
echo "=== cpu ==="
lscpu
lscpu -e=CPU,CORE,SOCKET,CLUSTER,CACHE,MAXMHZ,MINMHZ
for d in /sys/devices/system/cpu/cpu{0,6}/cache/index*; do
 echo "$d" $(cat "$d"/{level,type,size,coherency_line_size,shared_cpu_list})
done
for d in /sys/devices/system/cpu/cpufreq/policy* /sys/class/devfreq/*; do
 echo "$d"
 for f in "$d"/{affected_cpus,scaling_available_frequencies,scaling_governor,available_frequencies,governor,scaling_driver,scaling_min_freq,scaling_max_freq}; do
   if test -f "$f"; then echo "${f##*/} $(cat "$f")"; fi
 done
done
for d in /sys/class/thermal/thermal_zone*; do echo $(cat "$d"/type) $(cat "$d"/trip*temp); done
cat /sys/devices/system/cpu/{isolated,nohz_full} /sys/devices/system/clocksource/clocksource0/current_clocksource /proc/sys/kernel/sched_rt_runtime_us
ps -e -o cls,rtprio,psr,comm|grep -E 'irq/|kworker'|head -50
grep -E 'PREEMPT|_HZ=|HIGH_RES_TIMERS|CPU_ISOLATION|REMOTEPROC|RPMSG|AW_.*(UART|TWI|G2D|VIN|NPU|DMA)|BT_HIDP|UHID|HID_MICROSOFT|USB_XPAD|NO_HZ_FULL' /boot/config-$(uname -r)
echo "=== io ==="
lsblk -o NAME,MODEL,TYPE,SIZE,TRAN
lsusb -t
ls /sys/class/{pwm,spi_master,bluetooth,remoteproc} 2>/dev/null || :
for p in /sys/bus/i2c/devices/*; do echo "${p##*/} $(cat "$p"/name)"; done
cat /proc/asound/cards
lsmod
cat /proc/interrupts
grep -Ei 'twi|uart|pwm|spi|i2s|csi|mmc|usb|sensor' /sys/kernel/debug/pinctrl/*/pinmux-pins
grep -Ei 'apbs1|uart7|twi2 |gpu |npu |g2d |ve |i2s0|csi-master|isp ' /sys/kernel/debug/clk/clk_summary
for p in /sys/bus/platform/devices/*; do
  if test -e "$p/of_node/status"; then
    echo "${p##*/}" $(tr -d '\0' <"$p/of_node/status") "$(basename "$(readlink -f "$p/driver")")"
  fi
done
echo "=== runtime ==="
cat /sys/kernel/debug/pvr/{version,status} /sys/kernel/debug/viplite/{vip_info,clk_freq}
clinfo -l
vulkaninfo --summary 2>/dev/null |grep -E 'Version|deviceName|driverName'
eglinfo -B 2>/dev/null|grep -E 'platform:|OpenGL ES profile (renderer|version)'
ldconfig -p|grep -Ei 'lib(OpenCL|EGL|vulkan|venc|vdec|VIP|onnx|isp|avcodec|gstreamer)'
ls /dev/video* /dev/v4l* /dev/dma_heap/* /dev/dri/* /dev/cedar* /dev/g2d 2>/dev/null || :
media-ctl -p
dmesg |grep -Ei 'chip found|registering imx219|Timeout when sending 9th|vipLite driver|SCP |PSCI:|rgx.fw'|tail -35
