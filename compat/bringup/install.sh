#!/bin/bash
# Extract the bundle in a fresh directory on the Orange Pi first.
set -euo pipefail
cd "$(dirname "$0")"
dest=$HOME/r16-ro
units=$HOME/.config/systemd/user
for unit in duck-r16-ro duck-r16-replay; do
    if systemctl --user is-active --quiet "$unit"; then echo "stop $unit before installation" >&2; exit 1; fi
done
mkdir -p "$units"
if [[ ${1:-} = rollback ]]; then
    test -d "$dest"
    "$dest/apps.sh" stop
    mv "$dest" "$dest.withdrawn-$(date +%s%N)"
    if [[ -n ${2:-} ]]; then
        mv "$2" "$dest"
        cp "$dest"/duck-r16-*.service "$units/"
    else
        for unit in duck-r16-ro duck-r16-replay; do
            if test -f "$units/$unit.service"; then rm -- "$units/$unit.service"; fi
        done
    fi
    systemctl --user daemon-reload
    exit
fi
sha256sum --quiet -c models.sha256
test -f "$HOME/robot/onnxruntime-linux-aarch64-1.28.3/lib/libonnxruntime.so"
test "$PWD" != "$dest"
next=$(mktemp -d "$HOME/.r16-stage.XXXXXXXX")
cp -r -- robotd *.py *.sh duck-r16-*.service policies model.json models.sha256 mapping.toml walk-hd1910.toml "$next/"
if [[ -d "$dest" ]]; then
    for f in profiles history.jsonl current draft draft-replay capture.jsonl; do
        if [[ -e "$dest/$f" ]]; then cp -a "$dest/$f" "$next/"; fi
    done
    old="$dest.backup-$(date +%s%N)"
    mv "$dest" "$old"
    echo "backup=$old"
fi
mv "$next" "$dest"
python3 "$dest/calibration_store.py" init >/dev/null
cp "$dest"/duck-r16-*.service "$units/"
systemctl --user daemon-reload
sync -f "$HOME"
echo 'Installed. Neither backend has been started or enabled at boot.'
