#!/bin/bash
# UI only. Launch independently of the UART owner on a trusted LAN.
set -eu
cd "$(dirname "$0")"
addr=${1:-$(hostname -I | cut -d' ' -f1)}
export PYTHONPATH="$PWD:$PWD/web/deps"
exec /usr/bin/python3 web/remote.py --host "$addr" --port 8784
