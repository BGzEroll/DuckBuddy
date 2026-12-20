"""给机器人视觉前端生成等价的梯度幅值网络，比较可折叠的 1×1 输入缩放。"""

import os
from pathlib import Path

import numpy as np
import onnx
import onnxruntime
from onnx import helper as h
from onnx import numpy_helper as nh

p = Path("build/next/edges")
p.mkdir(exist_ok=True, parents=True)
os.chdir(p)
rng = np.random.default_rng(733)
shape = [1, 1, 160, 160]
x = h.make_tensor_value_info("x", 1, shape)
y = h.make_tensor_value_info("y", 1, [1, 1, 158, 158])
gx = np.asarray([[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]], dtype="f")
w = np.stack((gx, -gx, gx.T, -gx.T))[:, None]


def edge(name, fused):
    weights = {"k": w / 255 if fused else w, "sum": np.ones([1, 4, 1, 1], dtype="f")}
    ops = []
    if not fused:
        weights["scale"] = np.full([1, 1, 1, 1], 1 / 255, dtype="f")
        ops.append(h.make_node("Conv", ["x", "scale"], ["z"], kernel_shape=[1, 1]))
    ops.extend(
        [
            h.make_node(
                "Conv", ["x" if fused else "z", "k"], ["d"], kernel_shape=[3, 3]
            ),
            h.make_node("Relu", ["d"], ["r"]),
            h.make_node("Conv", ["r", "sum"], ["y"], kernel_shape=[1, 1]),
        ]
    )
    m = h.make_model(
        h.make_graph(
            ops, name, [x], [y], [nh.from_array(v, k) for k, v in weights.items()]
        ),
        opset_imports=[h.make_opsetid("", 12)],
        ir_version=7,
    )
    onnx.checker.check_model(m)
    onnx.save(m, name + ".onnx")
    return onnxruntime.InferenceSession(
        name + ".onnx", providers=["CPUExecutionProvider"]
    )


a = edge("edges", True)
b = edge("split", False)


def sample(i):
    f = rng.integers(0, 256, size=shape).astype("f")
    if i % 3 == 0:
        f = (f > 128).astype("f") * 255
    if i % 3 == 1:
        f = (f * 0.08 + np.linspace(0, 234, 160)).astype("f")
    return f


with open("edges.txt", "w") as ds:
    for i in range(48):
        np.save(f"input{i}.npy", sample(i))
        print(f"input{i}.npy", file=ds)
Path("split.txt").write_bytes(Path("edges.txt").read_bytes())
worst = 0.0
with open("edges.in", "wb") as inputs, open("edges.ref", "wb") as refs:
    for i in range(64):
        z = sample(i)
        z.tofile(inputs)
        val = a.run(None, {"x": z})[0]
        val.tofile(refs)
        worst = max(worst, abs(val - b.run(None, {"x": z})[0]).max())
        patches = np.lib.stride_tricks.sliding_window_view(z, (3, 3), axis=(-2, -1))
        manual = sum(abs(np.sum(patches * m, axis=(-1, -2))) for m in (gx, gx.T)) / 255
        assert np.max(abs(manual - val)) < 2e-6
print("FP32 max error", worst)
