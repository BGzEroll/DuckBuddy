#!/bin/bash
# 仅为镜像中的开发版用户服务设置永久的启动条件。撤销时也不自动启动。
set -eu
userctl(){ runuser -u orangepi -- env XDG_RUNTIME_DIR=/run/user/1000 systemctl --user "$@"; }
cd /home/orangepi/.config/systemd/user
for unit in robotd-dev padd-dev lifed-dev; do
    file=$unit.service.d/no-motion-lab.conf
    if [[ $1 == remove ]]; then
        rm -f "$file"
    else
        test "$1" = install
        test ! -e /run/duckbuddy-enable-motion
        userctl disable --now "$unit.service"
        mkdir -p "$unit.service.d"
        printf '[Unit]\nConditionPathExists=/run/duckbuddy-enable-motion\n' >"$file"
    fi
done
userctl daemon-reload
for unit in robotd-dev padd-dev lifed-dev; do
 userctl show "$unit.service" -p Id -p UnitFileState -p ActiveState
done
