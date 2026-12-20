#!/bin/bash
# 只输出资源类型、运行状态和版本，不输出地址、手柄名称或无线标识。
uname -rv
cat /sys/kernel/debug/mmc1/ios
cat /sys/kernel/debug/pm_genpd/pm_genpd_summary 2>/dev/null
for d in /sys/class/pwm/*; do echo "${d##*/} $(cat "$d"/npwm) channels";done
ls -d /dev/gpiochip* /dev/spidev* /dev/video* 2>/dev/null
for i in 0 7;do
 for d in /sys/devices/system/cpu/cpu$i/cpuidle/state*; do echo cpu$i $(cat "$d"/{name,latency,disable}); done
done
cat /sys/devices/system/cpu/online
for m in vin_v4l2 imx219 pvrsrvkm vipcore sunxi_ve g2d_sunxi aic8800_fdrv uhid /lib/modules/$(uname -r)/extra/pdb_uart.ko; do
 echo "$m $(modinfo -F vermagic "$m") $(modinfo -F version "$m") $(modinfo -F filename "$m")"
done
for d in /sys/bus/platform/devices/{3004000.msgbox,7080000.uart,5812000.sensor,5812020.sensor,2512000.twi,2519000.twi,251b000.twi,1800000.gpu,3600000.npu}; do
 echo "${d##*/} $(cat "$d"/power/runtime_status) $(readlink "$d"/driver)"
 for f in "$d"/of_node/{*pwdn,*twi_*,*mclk_id,clock-frequency,dma-names,*mname,reg,status}; do
   if test -f "$f"; then echo "${f##*/} $(od -An -tx1 "$f")"; fi
 done
done
for d in /sys/class/thermal/thermal_zone*; do
 echo "$(cat "$d/type")";for f in "$d"/trip*temp; do echo "$(cat "${f%temp}type") $(cat "$f")";done
done
btmgmt info 2>/dev/null | grep -E 'settings:|version [0-9]' | sed -E 's/^.* version ([0-9])/version \1/'
grep 'Handlers' /proc/bus/input/devices
iw dev wlan0 get power_save
iw dev wlan0 link|grep -E 'freq|signal|bitrate'
gst-inspect-1.0 --version |head -1
gst-inspect-1.0 |grep '^omx:'
amixer -c1 scontents|grep -E 'Capture [0-9]|PCM|AGC|Mixer|HPF|Line DAC' |head -50
sha256sum /boot/config-* /usr/lib/libNBGlinker.so /boot/dtb/allwinner/*zero3w*.dtb
for unit in robotd-dev padd-dev lifed-dev voiced-dev visiond-dev tofd-dev duck-wifi-setup duckbrain-openrouter duckweb-dev; do
 echo -n "$unit "
 runuser -u orangepi -- env XDG_RUNTIME_DIR=/run/user/1000 systemctl --user show "$unit.service" -p ActiveState -p UnitFileState --value|xargs
done
systemctl is-active pdb-uart7
ls -l /dev/pdb*
