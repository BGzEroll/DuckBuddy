#!/bin/bash
set -eu
root=$(cd "$(dirname "$0")/../../.." && pwd)
make -C "$root/code/pdb" -j4 factory
make -C "$root/code/lab" check-boot fixture
mkdir -p "$root/code/lab/build"
cd "$root/code/lab/build"
g++ -O2 -Wall -Werror -fsanitize=address,undefined "$root/code/lab/tests/flash.cpp" -o flash
./flash "$root/code/pdb/build/factory.bin"
g++ -O2 -std=c++17 -Wall -Werror "$root/code/lab/tests/servo.cpp" "$root"/code/orangepi/io/{direct,periodic,hardware}.cpp -pthread -o servo
./servo
for mode in -UPDB_JIG -DPDB_JIG; do
    g++ -O2 -Wall -Werror "$mode" "$root/code/lab/tests/center.cpp" -o center_test
    ./center_test
done
g++ -O2 -Wall -Werror "$root/code/lab/tests/pty.cpp" "$root/code/orangepi/io/direct.cpp" -Wl,--wrap=ioctl -o pty
python3 "$root/code/lab/tests/mixed.py"
python3 "$root/code/lab/tests/controller.py"
timeout 90 python3 -u "$root/code/lab/tests/test.py"
