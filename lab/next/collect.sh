#!/bin/bash
# 板上执行，保留短测与长测的原始数值，不读取图像、PCM 或任何凭据。
set -eu
for dir in next/data/*; do
    if [[ -d "$dir" && -s "$dir/done.json" ]]; then
        tag=${dir##*/}
        cp data/"$tag".csv "$dir/temp.csv"
        cp data/"$tag".log "$dir/run.log"
        if [[ -e next/data/$tag.thermal.txt ]]; then cp next/data/"$tag".thermal.txt "$dir/thermal-step.txt"; fi
    fi
done
for f in data/{uart-*,bench-*,match[56].*,packed[56].*,parallel*,dma-*,display-*,vk-*,grid-*,real-*,cache5.*,cache6.*,neon5.*,neon6.*,contend.*,split-*,edges-*,vklive.*,audio2*,disk-*,opp-*,radio-*,qos-*}; do
    if [[ -f "$f" ]]; then cp "$f" next/data/; fi
done
