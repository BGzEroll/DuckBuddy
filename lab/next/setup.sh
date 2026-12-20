#!/bin/bash
# 基于既有 lab 目录更新试验工具和模型。
set -euo pipefail
./next/stage.sh
tar cf - -C build/next/edges edges.{ref,in} edges.onnx split.onnx {edges,split}-{fp16,uint8,int16}.nb |
ssh "$BOARD" 'mkdir -p /tmp/db-lab/next/edges && tar xf - -C /tmp/db-lab/next/edges'
