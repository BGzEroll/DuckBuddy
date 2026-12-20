#!/bin/bash
set -u
export OPENBLAS_NUM_THREADS=1
for config in "16000 S16_LE" "44100 S16_LE" "48000 S16_LE" "48000 S24_LE" "96000 S16_LE"; do
 read -r rate fmt <<<"$config"
 echo "$rate $fmt"
 arecord -D hw:1,0 -t raw -f "$fmt" -r "$rate" -c 2 --period-size=256 --buffer-size=1024 -d1 --dump-hw-params >/dev/null
 echo "exit=$?"
done
python3 audio.py 256
python3 audio.py 128
