#!/bin/bash
set -eu
.venv/bin/python models.py
if ! test -d build/modelzoo/.git; then
 git clone --filter=blob:none --sparse https://github.com/ZIFENG278/ai-sdk.git build/modelzoo
fi
git -C build/modelzoo checkout --detach fc90006d0f6569da2f6726c2d8395877686f5aca
git -C build/modelzoo sparse-checkout set examples/resnet50 examples/lenet
.venv/bin/python classification.py
cp convert.sh build/models/
docker run --rm --network none -e ITERATIONS="${ITERATIONS:-48}" -v "$PWD/build/models:/work" -w /work ubuntu-npu:v2.0.10.2 bash -ec '
for m in mlp cnn stand; do
 for t in uint8 fp16 int16; do bash convert.sh "$m" "$t" >"$m-$t.log" 2>&1; done
done'
