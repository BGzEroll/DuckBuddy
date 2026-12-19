#!/bin/bash
set -euo pipefail
# Only called on the detached ext4 partition of the disposable r16 image.
loop=$1
sudo e2fsck -fn "$loop"
# ext4 also records the host's mount path in journaled superblocks. Drop the
# clean journal, clear freed blocks, then restore r16's 64 MiB internal journal.
sudo tune2fs -O ^has_journal -M / "$loop"
sudo zerofree "$loop"
sudo tune2fs -J size=64 "$loop"
sudo e2fsck -fn "$loop"
