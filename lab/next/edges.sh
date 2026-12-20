#!/bin/bash
set -eu
.venv/bin/python next/edges.py
cp convert.sh build/next/edges
docker run --rm --network none -v "$PWD/build/next/edges:/work" -w /work ubuntu-npu:v2.0.10.2 bash -ec '
for m in edges split; do
 for t in uint8 int16 fp16; do bash convert.sh "$m" "$t" >"$m-$t.log" 2>&1; done
done'
