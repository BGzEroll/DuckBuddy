#!/bin/bash
set -eu
# 文件名、DMA 模式、水位、探针周期、IRQ、调用核、频率、次数、一次 read 的容量、调频策略。
run_case() {
    local tag=$1 dma=$2 trigger=$3 probe=$4
    shift 4
    ./next/module.sh "$dma" "$trigger" "$probe" python3 -m next.uart "$tag" "$@"
    tail -1 next/data/"$tag".uart
}
run_case cyc100 3 0 0 6 6 100 2000 4096 dyn
run_case once100 2 0 0 6 6 100 2000 4096 dyn
run_case irq4base 0 1 0 4 6 100 1000 4096 dyn
run_case irqFast 0 1 0 6 6 100 1000 4096 perf
run_case cyc500 3 0 0 6 6 500 3000 4096 perf
run_case once500 2 0 0 6 6 500 3000 4096 perf
run_case chunk 3 0 0 6 6 500 1000 16 perf
