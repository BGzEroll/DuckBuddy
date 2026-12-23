#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
root=$PWD/../..
rev=4f95c077e11874ee2eae00cbe75e12a69ad4b0d1
src="$root/build/policy-r16"
mkdir -p "$src" build/policies
if git -C "$root/资料/DuckBuddy" cat-file -e "$rev^{commit}" 2>/dev/null; then
    git -C "$root/资料/DuckBuddy" archive "$rev" | tar xf - -C "$src"
else
    curl -fsSL "https://codeload.github.com/Animan-AI/DuckBuddy/tar.gz/$rev" | tar xz --strip-components=1 -C "$src"
fi
cp "$src/robotd/src/control.rs" "$src/robotd/src/reference.rs"
sed -n '/^const RAMP_REFUSE_RAD:/p; /^fn ramp_refusal(/,/^}/p; /^struct PackVerdict {/,/^}/p; /^fn judge_pack(/,/^}/p' \
    "$src/robotd/src/main.rs" >"$src/robotd/src/startup.rs"
cp mapping.toml build/
patch --batch --fuzz=0 -d "$src" -p1 <trace.patch
cp "$src/deploy/opi-image/r16/walk-hd1910.toml" build/
for file in "$root/资料/DuckBuddy/training/policies"/hd1910*.onnx; do
    if grep -qF "$(basename "$file")" models.sha256; then cp "$file" build/policies/; fi
done
cd build
if ! sha256sum --check --quiet ../models.sha256 2>/dev/null; then
    curl -fsSL https://github.com/Animan-AI/DuckBuddy/releases/download/opi-image-r16/duckbuddy-r16-upgrade.tar.gz -o r16.tgz
    echo '8a6e0238c2fbfd05e28e71cf1c91795ac1091b2ba872a200f98ea98b55c27a10  r16.tgz' | sha256sum -c
    tar xzf r16.tgz --strip-components=1 --wildcards 'duckbuddy-r16-upgrade/policies/hd1910*'
fi
sha256sum -c ../models.sha256
