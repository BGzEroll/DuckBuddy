#!/bin/bash
# Keep vendor motion units and their no-motion-lab conditions untouched.
set -eu
cd "$HOME/r16-ro"
drop="$XDG_RUNTIME_DIR/systemd/user/duckweb-dev.service.d"
names=(duck-ro-voiced duck-ro-visiond duck-ro-lifed duck-ro-padd duck-ro-tofd)
if [[ $1 == stop ]]; then
    for name in "${names[@]}"; do
        if systemctl --user is-active --quiet "$name"; then systemctl --user stop "$name"; fi
    done
    if [[ -f "$drop/90-readonly.conf" ]]; then
        rm -- "$drop/90-readonly.conf"
        systemctl --user daemon-reload
        systemctl --user restart duckweb-dev
    fi
    exit
fi
case "$1" in
    replay) unit=duck-r16-replay ;;
    live) unit=duck-r16-ro ;;
    *) exit 2 ;;
esac
systemctl --user is-active --quiet "$unit"
python3 -c 'from status import rpc; assert rpc("gateway.status")["motion_allowed"] is False'
mkdir -p "$drop"
printf '[Service]\nExecStart=\nExecStart=/usr/bin/python3 %%h/r16-ro/console_ro.py\n' >"$drop/90-readonly.conf"
systemctl --user daemon-reload
systemctl --user restart duckweb-dev
if [[ ${2:-} == console ]]; then exit 0; fi
start(){
    local name=$1 dir=$2
    shift 2
    if systemctl --user is-active --quiet "$name-dev"; then echo "$name-dev in use";return 1;fi
    systemd-run --user --collect --unit="duck-ro-$name" --working-directory="$HOME/$dir" \
       -p "PartOf=$unit.service" -p "Requisite=$unit.service" -p "After=$unit.service" \
       -p NoNewPrivileges=yes -p RuntimeMaxSec=25min "$@"
}
mkdir -p /tmp/padd
start tofd robot "$HOME/robot/tofd" --bus /dev/i2c-2 --socket /tmp/tofd.sock
start padd robot /usr/bin/env "SDL_GAMECONTROLLERCONFIG=$(cat "$HOME/robot/xbox-ble.sdlmap")" "$HOME/robot/padd" --socket /tmp/robotd.sock --tap-socket /tmp/padd/tap.sock --max-linear 0.2 --max-linear-backward 0.15 --max-angular 0.8
start lifed lifed /usr/bin/python3 "$HOME/lifed/lifed.py" --quiet --brain "" --trace /tmp/duck-ro-life.jsonl --state /tmp/duck-ro-life.json --card "" --audio-device null
start visiond visiond /usr/bin/python3 "$HOME/visiond/vision_console.py"
start voiced voiced "$HOME/voiced/.venv/bin/python" "$HOME/voiced/hearing.py" --pga -1
