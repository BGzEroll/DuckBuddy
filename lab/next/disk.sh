#!/bin/bash
set -eu
test ! -e /var/tmp/duck-lab-io
python3 suite.py disk-write 60 build/store
trap 'rm /var/tmp/duck-lab-io' EXIT
python3 -m next.storage idle dynamic performance isolated dynamic2
