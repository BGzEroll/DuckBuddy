#!/bin/bash
# Run from the uploaded tmpfs directory. Override the existing service for
# this boot only. Do not copy debug builds or service files onto the SD card.
set -eu
cd "$(dirname "$0")"
ram=$(pwd -P)
base="$HOME/r16-walk"
test "$(findmnt -no FSTYPE -T "$ram")" = tmpfs || { echo "请在内存盘安装" >&2; exit 1; }
if ! test -x "$ram/duck"; then echo "内存盘不可执行或缺少 duck" >&2; exit 1; fi
if systemctl is-active --quiet duck-core; then echo "先用原入口安全停机" >&2; exit 1; fi
for f in current policies models.sha256 walk-hd1910.toml; do
    test -e "$base/$f"
    ln -sfn "$base/$f" "$ram/$f"
done
cat >"$ram/runtime.conf" <<EOF
[Service]
WorkingDirectory=$ram
ExecStart=
ExecStart=/usr/bin/python3 -B $ram/walk.py run ground
Environment=PYTHONDONTWRITEBYTECODE=1
StandardOutput=truncate:$ram/controller.log
StandardError=inherit
EOF
sudo -S -p '' install -D -m 644 "$ram/runtime.conf" /run/systemd/system/duck-core.service.d/runtime.conf
sudo -S -p '' systemctl daemon-reload
test "$(systemctl show -p WorkingDirectory --value duck-core)" = "$ram"
