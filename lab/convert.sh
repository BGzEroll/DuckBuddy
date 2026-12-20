#!/bin/bash
# 在全志 ubuntu-npu:v2.0.10.2 内运行，工作目录为 models.py 输出目录
set -eu
export ACUITY_PATH=/root/acuity-toolkit-whl-6.30.22/bin
export VIV_SDK=/root/Vivante_IDE/VivanteIDE5.11.0/cmdtools
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TF_NUM_INTRAOP_THREADS=2 TF_NUM_INTEROP_THREADS=1
pegasus(){ python3 "$ACUITY_PATH/pegasus.py" "$@"; }
m=$1
case $m in
mlp) input=x; shape=64; output=y;;
cnn) input=x; shape=1,28,28; output=y;;
edges|split) input=x; shape=1,160,160; output=y;;
stand) input=obs; shape=61; output=actions;;
esac
pegasus import onnx --model "$m.onnx" --inputs "$input" --input-size-list "$shape" --outputs "$output" --output-model "$m.json" --output-data "$m.data"
pegasus generate inputmeta --model "$m.json" --separated-database --input-meta-output "$m.yml"
sed -i "s/dataset.txt/$m.txt/;s/category: image/category: undefined/;s/reverse_channel: true/reverse_channel: false/" "$m.yml"
type=$2
args=()
dtype=float
if [[ $type != fp16 ]]; then
  dtype=quantized
  quantizer=asymmetric_affine
  if [[ $type == int16 ]]; then quantizer=dynamic_fixed_point; fi
  pegasus quantize --iterations "${ITERATIONS:-48}" --model "$m.json" --model-data "$m.data" --device CPU --with-input-meta "$m.yml" --rebuild --model-quantize "$m.$type.quantize" --quantizer "$quantizer" --qtype "$type"
  args=(--model-quantize "$m.$type.quantize")
fi
pegasus export ovxlib --model "$m.json" --model-data "$m.data" --dtype "$dtype" "${args[@]}" --batch-size 1 --target-ide-project linux64 --optimize VIP9000NANODI_PLUS_PID0X1000003B --viv-sdk "$VIV_SDK" --pack-nbg-unify --with-input-meta "$m.yml" --output-path "$m-$type/net"
cp "${m}-${type}_nbg_unify/network_binary.nb" "$m-$type.nb"
