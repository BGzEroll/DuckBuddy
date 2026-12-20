#!/bin/bash
set -eu
mkdir -p build/next
aarch64-linux-gnu-g++ -std=c++17 -O3 -Wall next/serial.cpp -o build/next/serial
make -s -C ../code/orangepi/driver ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- KDIR=$(realpath build/headers/usr/src/linux-headers-6.6.98-sun60iw2)
cp ../code/orangepi/driver/pdb_uart.ko build/next/
mkdir -p build/next/dvfs
cp next/dvfs/{Makefile,duck_freq.c} build/next/dvfs/
make -s -C build/headers/usr/src/linux-headers-6.6.98-sun60iw2 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- M="$PWD/build/next/dvfs" modules
