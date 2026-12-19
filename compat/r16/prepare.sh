#!/bin/bash
# Create a disposable patched source tree without another Git repository.
set -euo pipefail
cd "$(dirname "$0")"
src=$1
rev=4f95c077e11874ee2eae00cbe75e12a69ad4b0d1
mkdir "$src"
if git -C ../../资料/DuckBuddy cat-file -e "$rev^{commit}" 2>/dev/null; then
    git -C ../../资料/DuckBuddy archive "$rev" | tar -xf - -C "$src"
else
    curl -fsSL --retry 3 "https://codeload.github.com/Animan-AI/DuckBuddy/tar.gz/$rev" |
        tar -xz --strip-components=1 -C "$src"
fi
patch -d "$src" -p1 --fuzz=0 <r16.patch
cp gateway.rs "$src/duck-control/src/"
cp build.rs "$src/duck-control/"
mkdir -p "$src/duck-control/examples"
cp tests/robot_io.rs "$src/duck-control/examples/"
mkdir -p "$src/hardware/original/mjcf"
ln -s ../../rev-a/mjcf/assets "$src/hardware/original/mjcf/assets"
