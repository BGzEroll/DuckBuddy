#!/bin/bash
set -eu
root=$(cd "$(dirname "$0")/../.." && pwd)
make -C "$root/code/pdb" -j4 all rescue bench-images
mkdir -p "$root/build/direct/tests"
cd "$root/build/direct/tests"
g++ -O2 -Wall -Werror -fsanitize=address,undefined "$root/code/tests/flash.cpp" -o flash
./flash "$root/code/pdb/build/factory.bin"
g++ -O2 -std=c++17 -Wall -Werror "$root/code/tests/servo.cpp" "$root"/code/orangepi/io/{direct,periodic,hardware}.cpp -pthread -o servo
./servo
g++ -O2 -Wall -Werror "$root/code/tests/pty.cpp" "$root/code/orangepi/io/direct.cpp" -Wl,--wrap=ioctl -o pty
python3 "$root/code/tests/mixed.py"
python3 "$root/code/tests/controller.py"
timeout 90 python3 -u "$root/code/tests/test.py"
