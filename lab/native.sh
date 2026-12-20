#!/bin/bash
set -eu
ort=${ORT:-$HOME/robot/onnxruntime-linux-aarch64-1.28.3}
gcc -O2 -Ibuild/net/usr/include render.c -l:libvulkan.so.1 -lEGL -lGLESv2 -o build/render
g++ -O3 vip.cpp -lNBGlinker -lVIPhal -o build/vip
gcc -O3 -Ibuild g2d.c -o build/g2d -lNBGlinker -lVIPhal
gcc -O3 gpu.c -o build/gpu -lOpenCL -lm
g++ -O3 ort.cpp -I"$ort/include" -L"$ort/lib" -Wl,-rpath,"$ort/lib" -lonnxruntime -o build/ort
gcc -O2 vin.c -lAWIspApi -lisp -lisp_ini -lpthread -ldl -lm -o build/vin
