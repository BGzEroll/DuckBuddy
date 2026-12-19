#!/bin/bash
set -eu
cd "$(dirname "$0")"
root=$1
test -n "$root" && test "$root" != /
test "$(readlink "$root/etc/systemd/system/serial-getty@ttyS7.service")" = /dev/null
test -x "$root/usr/local/sbin/select-uart7"
test -x "$root/usr/bin/fuser"
test -x "$root/usr/sbin/insmod"
test -e "$root/etc/systemd/system/multi-user.target.wants/pdb-uart7.service"
test ! -e "$root/home/orangepi/.config/systemd/user/default.target.wants/robotd-dev.service"
grep -Fx 'user_overlays=pdb-uart7' "$root/boot/orangepiEnv.txt"
grep -q '^dialout:.*orangepi' "$root/etc/group"
ko="$root/usr/lib/modules/6.6.98-sun60iw2/extra/pdb_uart.ko"
test "$(modinfo -F vermagic "$ko")" = "$(modinfo -F vermagic "$(dirname "$ko")/uhid.ko")"
a=$root/boot/dtb/allwinner
dt=$(mktemp)
fdtoverlay -i "$a/sun60i-a733-orangepi-zero3w.dtb" -o "$dt" "$a"/overlay/sun60i-a733-{i2c2,uart7,microduck-aic3104}.dtbo "$root/boot/overlay-user/pdb-uart7.dtbo"
uart=$(fdtget "$dt" /__symbols__ uart7)
test "$(fdtget -t u "$dt" "$uart" assigned-clock-rates)" = 16666667
test "$(fdtget "$dt" "$uart" dma-names)" = "tx fake_rx"
rm "$dt"
systemd-analyze verify --root="$root" pdb-uart7.service
systemd-tmpfiles --root="$root" --create duck-gateway.conf
trap 'rm -f "$root"/{qemu,arm.py,tmp/test.toml,tmp/robotd.sock,run/robotd/identity.json,run/duck-gateway/transaction}; rmdir "$root"/run/{robotd,duck-gateway} || true' EXIT
install -m755 "$(command -v qemu-aarch64)" "$root/qemu"
install -m644 arm.py "$root/arm.py"
env -i HOME=/home/orangepi PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 \
    chroot --userspec=1000:1000 --groups=20 "$root" /qemu /usr/bin/python3 -B /arm.py
