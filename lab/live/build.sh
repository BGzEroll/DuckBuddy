#!/bin/bash
set -eu
gcc -std=gnu11 -O3 -Wall -Ibuild vin.c live/encode.c live/detect.c -o build/vin -lAWIspApi -lisp -lisp_ini -lpthread -ldl -lm -lvencoder -lMemAdapter -lavcodec -lavutil -Wl,--no-as-needed -lOpenCL -lNBGlinker -lVIPhal
