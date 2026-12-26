#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
make -C code/orangepi -j4
mkdir -p build/walk
for tool in capture bench; do
  aarch64-linux-gnu-g++ -std=c++17 -Wall -Wextra -Werror -O2 -Icode/orangepi/io "compat/walk/$tool.cpp" code/orangepi/build/libio.a -o "build/walk/$tool"
done
