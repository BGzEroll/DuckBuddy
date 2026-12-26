#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
out=build/walk/center
mkdir -p "$out/orangepi/driver"
cp code/orangepi/driver/{Makefile,pdb_uart.c,*.h} "$out/orangepi/driver/"
cp -r code/protocol "$out/"
make -C "$out/orangepi/driver" KDIR="${KDIR:?BSP headers required}" KCFLAGS=-DPDB_JIG
aarch64-linux-gnu-g++ -DPDB_JIG -std=c++17 -O2 -Wall -Wextra -Werror -Icode/orangepi/io \
  compat/walk/center.cpp code/orangepi/io/{hardware,direct}.cpp -o "$out/center"
