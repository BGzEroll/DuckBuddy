#!/bin/bash
set -eu
cd next
gcc -I../build/net/usr/include -O3 gpu/interop.c -o interop -lOpenCL -lGLESv2 -lEGL -l:libvulkan.so.1
gcc -I../build/net/usr/include -O3 gpu/vkcheck.c gpu/vkc.c -o vkcheck -l:libvulkan.so.1
gcc -I../build/net/usr/include -O3 -march=armv8.2-a+fp16 -ffp-contract=fast gpu/bench.c gpu/vkc.c -o bench -l:libvulkan.so.1 -lGLESv2 -lEGL -lOpenCL -lm
gcc -O3 -Wall -march=armv8.2-a+fp16 gpu/match.c -o match -lOpenCL
