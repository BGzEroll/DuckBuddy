"""从交付的 ONNX 恢复训练参数，无需私有运行目录或训练日志。"""

from pathlib import Path
import sys
import numpy as np
import onnx
from onnx import numpy_helper
from network import numpy_action


def restore(path, out):
    import onnxruntime as ort

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    p = {v.name: numpy_helper.to_array(v) for v in onnx.load(path).graph.initializer}
    centers = np.column_stack([p["centers"], p["prior"]])
    weights = np.stack([p[key] for key in ["bias", "pitch", "roll", "deflection"]], axis=1)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    net = ort.InferenceSession(path, options, providers=["CPUExecutionProvider"])
    poses = np.loadtxt("starts.csv", delimiter=",")
    for name, goal in [("up", 1), ("down", -1)]:
        mask = np.sign(p["goal"][:, 0]) == goal
        c, w = centers[mask], weights[mask]
        errors = []
        for row in np.vstack([poses, c[:, :30]]):
            x = np.array([*row, 21.0, -15.0, goal], dtype="f")
            pred = net.run(None, {"obs": x[None]})[0][0]
            errors.append(abs(pred - numpy_action(x, c, w)).max())
        print(name, "kernels", len(c), "max error (deg)", max(errors))
        assert max(errors) < 0.001
        np.savez(out / name, c=c, w=w)


if __name__ == "__main__":
    restore(*sys.argv[1:])
