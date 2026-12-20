#!/bin/bash
set -eu
./pcm.sh env OPENBLAS_NUM_THREADS=1 timeout 15 python3 -m next.echo "$1" >"next/data/echo$1.txt" 2>&1
