#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
root=$(realpath ../..)
src="$root/build/bring/src"
rev=4f95c077e11874ee2eae00cbe75e12a69ad4b0d1
previous=fcc349034959690be8b7df40f2d4dc25fd7da5e3
mkdir -p "$src"
git -C "$root" show "$previous:compat/r16/r16.patch" >"$root/build/bring/base.patch"
if git -C "$root/资料/DuckBuddy" cat-file -e "$rev^{commit}" 2>/dev/null; then
    git -C "$root/资料/DuckBuddy" archive "$rev" | tar xf - -C "$src"
else
    curl -fsSL "https://codeload.github.com/Animan-AI/DuckBuddy/tar.gz/$rev" | tar xz --strip-components=1 -C "$src"
fi
mkdir -p "$src/hardware/original/mjcf"
ln -sfn ../../rev-a/mjcf/assets "$src/hardware/original/mjcf/assets"
# Import only the r16 config registry and workbench changes. Its writable
# library is absent from this tree, even on hosts with test/r16-compat.
sed -n '/^--- a\/robotd-params\/src\/lib.rs/,/^--- a\/robotd\/src\/main.rs/{ /^--- a\/robotd\/src\/main.rs/d;p;}
/^--- a\/tools\/bringup\/agent.py/,/^--- a\/tools\/servo\/bam_record.py/{ /^--- a\/tools\/servo\/bam_record.py/d;p;}' "$root/build/bring/base.patch" | patch -p1 --batch --fuzz=0 -d "$src"
for patch in ../policy/trace.patch robotd.patch workbench.patch; do
    patch -d "$src" --batch --fuzz=0 -p1 <"$patch"
done
python3 agent_build.py "$src/tools/bringup/agent.py"
cp build.rs "$src/robotd/"
cp monitor.rs ../policy/{gateway,travel,tilt,staged}.rs "$src/robotd/src/"
