#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
w=$1
root=$w/root
mountpoint -q "$root"
test -f "$root/etc/duckbuddy-image-release"
pkg=$w/upgrade
(
    cd "$root"
    sha256sum home/orangepi/robot/{robotd,duck.toml,walk.toml} usr/local/bin/duck-model boot/orangepiEnv.txt > "$w/before.sha"
    "$pkg/install.py" install --root "$root"
    cmp home/orangepi/robot/robotd "$w/src/target/aarch64-unknown-linux-gnu/release/robotd"
    "$pkg/install.py" restore --root "$root"
    sha256sum -c "$w/before.sha"
    test ! -e usr/lib/aarch64-linux-gnu/libduckgateway.so
    test ! -L etc/systemd/system/serial-getty@ttyS7.service
    rm -rf var/backups/duck-gateway-r16-restored-*
    "$pkg/install.py" image --root "$root"
)
./tests/image.sh "$root"
cd "$root"
rm -f etc/ssh/ssh_host_* etc/ssl/{private/ssl-cert-snakeoil.key,certs/ssl-cert-snakeoil.pem} \
    etc/brlapi.key etc/shadow- etc/gshadow- var/lib/systemd/random-seed var/lib/dbus/machine-id
rm -rf home/orangepi/{.ssh,.local/share/keyrings,.cache} root/.ssh \
    etc/NetworkManager/system-connections/* var/lib/NetworkManager/* var/lib/bluetooth/* var/log/journal/*
find var/log -type f -exec truncate -s0 {} +
find home root -name '*_history' -type f -delete
sed -i -E 's/^(root|orangepi):[^:]*:/\1:!:/' etc/shadow
echo uninitialized >etc/machine-id
test -L etc/systemd/system/ssh.service.wants/sshd-keygen.service
test -L etc/systemd/system/multi-user.target.wants/orangepi-firstrun.service
test -L etc/systemd/system/multi-user.target.wants/duck-firstboot.service
test ! -e var/lib/duck/firstboot.done
test -z "$(find home root etc -name authorized_keys -o -name '*.nmconnection' -o -name '*_history')"
test -z "$(grep -rl -- 'BEGIN .*PRIVATE KEY-----' home root etc || :)"
awk -F: '$2 !~ /^[!*]/ {exit 1}' etc/shadow
echo 'Gateway EXPERIMENTAL / 未经实机验证。仅 HD-1910 2S。' >>etc/motd
