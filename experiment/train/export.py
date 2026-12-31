"""将两个目标的局部专家合并成单个 33→14 的条件网络。"""

import sys
import numpy as np
import onnx
from onnx import helper as oh, numpy_helper as nh, TensorProto as T

nodes = []
params = []


def const(name, x):
    params.append(nh.from_array(np.asarray(x, dtype=np.float32), name))
    return name


def op(kind, *args, **attrs):
    y = "v" + str(len(nodes))
    nodes.append(oh.make_node(kind, list(args), [y], **attrs))
    return y


def cols(name, indices):
    key = "indices" + str(len(nodes))
    params.append(nh.from_array(np.asarray(indices, dtype=np.int64), key))
    return op("Gather", name, key, axis=1)


up, down = [np.load(f) for f in sys.argv[1:3]]


def centers(data):
    c = data["c"]
    return np.pad(c, ((0, 0), (0, 31 - c.shape[1])))


c = np.vstack([centers(up), centers(down)])


def weights(data):
    w = data["w"]
    return np.pad(w, ((0, 0), (0, 4 - w.shape[1]), (0, 0)))


w = np.vstack([weights(up), weights(down)])
condition = np.r_[np.ones(len(up["c"])), -np.ones(len(down["c"]))]
err = op("Sub", cols("obs", range(30)), const("centers", c[:, :30]))
energy = op(
    "MatMul",
    op("Mul", err, err),
    const("metric", np.array([1] * 14 + [0.13] * 14 + [0.6, 0.6])[:, None] / -80),
)
select = op(
    "Sub", op("Mul", cols("obs", [32]), const("goal", condition[:, None] * 10000)), const("offset", 10000.0)
)
select = op("Add", select, const("prior", c[:, 30:31]))
attn = op("Softmax", op("Add", energy, select), axis=0)
value = const("bias", w[:, 0])
for j, key in enumerate(("pitch", "roll")):
    feedback = op("Add", cols(err, [28 + j]), op("Mul", cols("obs", [30 + j]), const("dt_" + key, 0.06)))
    value = op("Add", value, op("Mul", feedback, const(key, w[:, j + 1])))
deflection = op("Relu", op("Sub", cols("obs", [19]), cols("obs", [5])))
value = op("Add", value, op("Mul", deflection, const("deflection", w[:, 3])))
prior = cols("obs", range(14))
mean = op("MatMul", op("Transpose", attn), value)
nodes.append(oh.make_node("Add", [prior, op("Mul", op("Sub", mean, prior), const("mix", 0.23))], ["target"]))
model = oh.make_model(
    oh.make_graph(
        nodes,
        "debug-transfer",
        [oh.make_tensor_value_info("obs", T.FLOAT, [1, 33])],
        [oh.make_tensor_value_info("target", T.FLOAT, [1, 14])],
        params,
    ),
    opset_imports=[oh.make_opsetid("", 17)],
    ir_version=9,
)
onnx.checker.check_model(model)
onnx.save(model, sys.argv[3])
