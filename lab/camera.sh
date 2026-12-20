#!/bin/bash
set -eu
test ! -e /dev/video0
test ! -e /dev/video8
test "$(modinfo -F vermagic imx219)" = "$(modinfo -F vermagic build/imx219.ko)"
if fuser /dev/media0 /dev/v4l-subdev*; then exit 1; fi
restore(){
    rmmod vin_v4l2 || :
    rmmod imx219 || :
    modprobe imx219
    modprobe vin_v4l2
}
trap restore EXIT
rmmod vin_v4l2
rmmod imx219
insmod build/imx219.ko
modprobe vin_v4l2
sleep 1
dmesg|tail -55|grep -E 'duck-lab|imx219|TWI BUS|SCL clk' >data/camera.txt
ls /dev/video*
