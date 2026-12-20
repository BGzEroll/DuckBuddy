#!/bin/bash
# 开发机在 lab 目录运行。只构建，不切换板端驱动。
set -eu
./next/build.sh
./next/shaders.sh
./next/scp/build.sh
make build/tof build/period build/store
