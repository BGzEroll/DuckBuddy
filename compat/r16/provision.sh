#!/bin/bash
# Supply the tester's own login on a local copy of the image. Never bundle that copy.
set -eu
img=$(realpath "${1:?用法 sudo bash provision.sh 解压后的.img [公钥.pub]}")
test -f "$img"
test "$(id -u)" -eq 0
root=$(mktemp -d)
trap 'umount "$root" && rmdir "$root"' EXIT
mount -o loop,offset=33554432,nosuid,nodev,noexec "$img" "$root"
test -f "$root/etc/duck-gateway-release"
grep -qx uninitialized "$root/etc/machine-id"
echo "请设置自己的 orangepi 登录密码"
hash=$(openssl passwd -6)
test -n "$hash"
sed -i "s|^orangepi:[^:]*:|orangepi:$hash:|" "$root/etc/shadow"
if [ "$#" -gt 1 ]; then
    ssh-keygen -lf "$2" >/dev/null
    grep -Eq '^(ssh-|ecdsa-|sk-)' "$2"
    install -d -o 1000 -g 1000 -m700 "$root/home/orangepi/.ssh"
    install -o 1000 -g 1000 -m600 "$2" "$root/home/orangepi/.ssh/authorized_keys"
fi
