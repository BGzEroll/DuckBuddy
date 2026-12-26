#!/bin/bash
# On the board, from the controller directory. No automatic start or restart.
set -eu
cd "$(dirname "$0")"
sed -e "s|@USER@|$(id -un)|g" -e "s|@DIR@|$PWD|g" duck-core.service >.duck-core.service
sudo -S -p '' install -m 644 .duck-core.service /etc/systemd/system/duck-core.service
unlink .duck-core.service
sudo -S -p '' systemctl daemon-reload
mkdir -p "$HOME/.local/bin"
ln -sfn "$PWD/duck" "$HOME/.local/bin/duck"
