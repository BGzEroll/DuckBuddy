#!/bin/bash
set -eu
export PATH="$PWD/build/net/usr/bin:$PATH"
mkdir -p build/next
python3 next/gpu/kernels.py
for f in next/gpu/*.comp; do
    glslangValidator -V "$f" -o "build/next/$(basename "$f" .comp).spv"
done
for s in build/next/kernels/*.spv build/next/*.spv; do spirv-val "$s"; done
