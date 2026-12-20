"""可重复的仿真输入与 CPU 参考。模型、标定集和中间文件只写 build。"""

import os
import shutil
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
from onnx import helper as h
from onnx import numpy_helper as nh

root = Path("build/models")
root.mkdir(parents=True, exist_ok=True)
shutil.copy("../资料/DuckBuddy/policies/alpha_stand.onnx", root / "stand.onnx")
os.chdir(root)
rng = np.random.default_rng(733)


def model(name, shape, layers, weights):
    x = h.make_tensor_value_info("x", 1, shape)
    y = h.make_tensor_value_info("y", 1, [1, 10])
    arrays = [
        nh.from_array((rng.standard_normal(s) * 0.06).astype("f"), k)
        for k, s in weights.items()
    ]
    m = h.make_model(
        h.make_graph(layers, name, [x], [y], arrays),
        opset_imports=[h.make_opsetid("", 12)],
        ir_version=7,
    )
    onnx.checker.check_model(m)
    onnx.save(m, name + ".onnx")


node = h.make_node
model(
    "mlp",
    [1, 64],
    [
        node("Gemm", ["x", "w", "b"], ["z"], transB=1),
        node("Relu", ["z"], ["r"]),
        node("Gemm", ["r", "v", "c"], ["y"], transB=1),
    ],
    {"w": (128, 64), "b": (128,), "v": (10, 128), "c": (10,)},
)
model(
    "cnn",
    [1, 1, 28, 28],
    [
        node("Conv", ["x", "w", "b"], ["z"], kernel_shape=[3, 3]),
        node("Relu", ["z"], ["r"]),
        node("MaxPool", ["r"], ["p"], kernel_shape=[2, 2], strides=[2, 2]),
        node("Flatten", ["p"], ["f"]),
        node("Gemm", ["f", "v", "c"], ["y"], transB=1),
    ],
    {"w": (12, 1, 3, 3), "b": (12,), "v": (10, 12 * 13 * 13), "c": (10,)},
)
for name in ["mlp", "cnn", "stand"]:
    s = ort.InferenceSession(name + ".onnx", providers=["CPUExecutionProvider"])
    x = s.get_inputs()[0]
    print(name, x.shape, x.name, s.get_outputs()[0].name)
    with open(name + ".txt", "w") as ds:
        for i in range(48):
            a = rng.uniform(-1, 1, x.shape).astype("f")
            np.save(f"{name}{i}.npy", a)
            print(f"{name}{i}.npy", file=ds)
    with open(name + ".in", "wb") as f, open(name + ".ref", "wb") as g:
        for i in range(64):
            a = rng.uniform(-1, 1, x.shape).astype("f")
            a.tofile(f)
            s.run(None, {x.name: a})[0].tofile(g)
