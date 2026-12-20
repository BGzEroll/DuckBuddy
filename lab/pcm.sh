#!/bin/bash
# 仅暂停使用声卡的离线语音进程，系统网络服务保持运行
set -eu
userctl(){ runuser -u orangepi -- env XDG_RUNTIME_DIR=/run/user/1000 systemctl --user "$@"; }
if userctl is-active --quiet duck-wifi-setup.service; then
 trap 'userctl start duck-wifi-setup.service' EXIT
 userctl stop duck-wifi-setup.service
fi
"$@"
