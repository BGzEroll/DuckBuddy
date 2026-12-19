#!/bin/bash
# Use an empty directory on a filesystem with >= 20 GiB available.
set -euo pipefail
cd "$(dirname "$0")"
here=$PWD
w=$(realpath -m "${1:?build.sh WORK}")
mkdir -p "$w"/{tmp,dist,root}
export TMPDIR=$w/tmp
src=$w/src
out=$w/dist
base=DuckBuddy-opizero3w-trixie-r16-console
name=DuckBuddy-r16-gateway-experimental
up=duckbuddy-r16-upgrade.tar.gz
for f in "$base.7z" "$up"; do
    if ! test -e "$w/$f"; then
        curl -fLSs --retry 3 "https://github.com/Animan-AI/DuckBuddy/releases/download/opi-image-r16/$f" -o "$w/$f.part"
        mv "$w/$f.part" "$w/$f"
    fi
done
(
    cd "$w"
    echo "42c1273b6cb42ee8a3aa7da4ee90603262f528911ee8616fad05eee57cb9c651  $base.7z
8a6e0238c2fbfd05e28e71cf1c91795ac1091b2ba872a200f98ea98b55c27a10  $up" | sha256sum -c -
    tar xzf "$up"
)
./prepare.sh "$src"
./library.sh "$w/native"
CXX=aarch64-linux-gnu-g++ ./library.sh "$w/arm"
make -B -C ../../code/pdb -j4
cp ../../code/pdb/build/pdb.bin "$out"
arm-none-eabi-strip -g -o "$out/pdb.elf" ../../code/pdb/build/pdb.elf
arm-none-eabi-objcopy -O binary "$out/pdb.elf" "$w/check.bin"
cmp "$out/pdb.bin" "$w/check.bin"
make -B -C ../../code/orangepi -j2 CXX=aarch64-linux-gnu-g++
g++ -O2 -std=c++17 -Wall -Wextra -Werror tests/frames.cpp ../../code/orangepi/io/pdb.cpp -o "$w/frames"
"$w/frames" ../../docs/GATEWAY.md
(
    cd "$src"
    export CARGO_PROFILE_TEST_DEBUG=0 CARGO_PROFILE_DEV_DEBUG=0 GATEWAY_LIB=$w/native LD_LIBRARY_PATH=$w/native
    cargo test --locked -j4 -p duck-control -p robotd -p robotd-params
    cargo clippy --locked -j4 -p duck-control -p robotd -p robotd-params --no-deps -- -D warnings
    cargo build -j4 --locked -p duck-control --example robot_io
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_RUSTFLAGS="--remap-path-prefix=$HOME/.cargo=/cargo --remap-path-prefix=$PWD=/src --remap-path-prefix=$HOME=/builder"
    GATEWAY_LIB=$w/arm cargo build -j4 --locked --release -p robotd --target aarch64-unknown-linux-gnu
)
ruff check --select F,E9 tools tests install.py "$src"/tools/{bringup,servo/bam_record.py,servo/latency_test.py}
shellcheck ./*.sh tools/duck-* tests/*.sh
(
    cd "$src/tools/bringup"
    sed -n '/^<script>$/,/^<\/script>$/p' index.html | sed '1d;$d' | node --check
    python3 -m unittest test_zero_calibration
    PYTHONPATH=../joint_align MUJOCO_GL=osmesa python3 -c 'import server; assert len(server.Renderer().render([0]*15,[0,0,-1],"iso")) > 1000'
)
kit=$w/bringup
mkdir -p "$kit"/{tools/bringup,hardware/original/mjcf}
cp "$src"/tools/bringup/{agent.py,app.py,index.html} "$kit/tools/bringup/"
cp -r "$src/tools/joint_align" "$kit/tools/"
find "$kit/tools" -type d -name __pycache__ -exec rm -r {} +
cp -r "$src/hardware/rev-a/mjcf/assets" "$kit/hardware/original/mjcf/"
cp "$out/pdb.elf" "$src"/{LICENSE,NOTICE,UPSTREAM-CHANGES.md} README.md "$kit/"
cp README.md VALIDATION.md provision.sh "$out/"
cp "$src"/{LICENSE,NOTICE,UPSTREAM-CHANGES.md} "$out/"
{
    echo "EXPERIMENTAL / 未经实机验证"
    echo "Gateway $(git rev-parse HEAD)"
    echo "Animan-AI/DuckBuddy opi-image-r16 4f95c077e11874ee2eae00cbe75e12a69ad4b0d1"
    sha256sum "$src/Cargo.lock" "$w/$base.7z" "$w/$up" ../../code/pdb/build/include/*
    rustc -V
    cargo -V
    dpkg-query -W gcc-arm-none-eabi g++-14-aarch64-linux-gnu qemu-user 7zip device-tree-compiler
    python3 -V
    node -v
    python3 -m pip freeze | grep -Ei '^(ruff|mujoco|numpy|pyserial|pillow)=='
} | sed -e "s|$w/||g" > "$out/BUILD.txt"
cd "$w"
test ! -e "$base.img"
7z x -bso0 "$base.7z"
echo "511061bcffdc6920448a323c97d10004a894ed42fb73430b7820f76b609e042a  $base.img" | sha256sum -c -
mv "$base.img" "$name.img"
loop=$(sudo losetup --find --show --offset 33554432 "$name.img")
cleanup() {
    if mountpoint -q root; then sudo umount root; fi
    sudo losetup -d "$loop"
}
trap cleanup EXIT
sudo mount -o nosuid,nodev "$loop" root
r=$w/root/home/orangepi/robot
cmp "$r/robotd" duckbuddy-r16-upgrade/bin/robotd
cmp "$r/walk.toml" "$src/deploy/opi-image/r16/walk-hd1910.toml"
for f in duckbuddy-r16-upgrade/policies/hd*.onnx; do
    cmp "$f" "$r/policies/${f##*/}"
done
for f in "$src"/deploy/opi-image/r16/console/*; do
    if [[ ${f##*/} != vision_console.py ]]; then cmp "$f" "$r/../duckweb/${f##*/}"; fi
done
sha256sum root/opt/linux-headers-*.deb duckbuddy-r16-upgrade/{bin/robotd,policies/hd*.onnx} >> dist/BUILD.txt
dpkg-deb -x root/opt/linux-headers-current-sun60iw2_1.0.2_arm64.deb headers
driver=$here/../../code/orangepi/driver
make -C "$driver" ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- KDIR="$w/headers/usr/src/linux-headers-6.6.98-sun60iw2" -B
dtc -@ -I dts -O dtb -o "$driver/pdb-uart7.dtbo" "$driver/pdb-uart7.dts"
"$here/stage.sh" "$src" "$w/upgrade" "$w/arm"
cp "$here/README.md" dist/BUILD.txt upgrade/
cp -r "$driver"/*.c "$driver"/*.h "$driver"/Makefile "$driver"/*.dts upgrade/
rm -f upgrade/*.mod.c
cp /usr/share/common-licenses/GPL-2 upgrade/
cp upgrade/files/etc/duck-gateway-release bringup/
tar czf "dist/$name-upgrade.tar.gz" upgrade
tar czf "dist/$name-bringup.tar.gz" bringup
sudo "$here/finalize.sh" "$w"
"$here/tests/run.sh" "$src" "$w/sim" "$r/duck.toml"
sudo umount root
"$here/seal.sh" "$loop"
cleanup
trap - EXIT
if LC_ALL=C grep -aFq "$HOME/" "$name.img"; then
    echo 'Host path in image' >&2
    exit 1
fi
sha256sum "$name.img" >"dist/$name.img.sha256"
7z a -bso0 -mx=1 -mmt=4 "dist/$name.img.7z" "$name.img"
7z x -so "dist/$name.img.7z" | sha256sum | cmp - <(cut -d' ' -f1 "dist/$name.img.sha256" | sed 's/$/  -/')
cd dist
sha256sum ./* > ../SHA256SUMS
mv ../SHA256SUMS .
sha256sum -c SHA256SUMS
