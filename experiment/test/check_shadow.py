import numpy as np
import onnxruntime as ort
import sys

rows = np.loadtxt(sys.argv[1])
opts = ort.SessionOptions()
opts.intra_op_num_threads = 1
net = ort.InferenceSession(sys.argv[2], opts, providers=["CPUExecutionProvider"])
errors = []
for r in rows:
    y = net.run(None, {"obs": r[None, 8:41].astype("f")})[0][0]
    errors.append(abs(y - r[41:]))
print("rows", len(rows), "projection", rows[:, 5].sum(), "max delta deg", np.max(errors))
dt = np.diff(rows[:, 1])
for name, x in zip(
    ("servo", "imu", "compute", "all", "jitter"),
    [
        rows[:, 2] - rows[:, 1],
        rows[:, 3] - rows[:, 2],
        rows[:, 4] - rows[:, 3],
        rows[:, 4] - rows[:, 1],
        abs(dt - 2e7),
    ],
):
    print(name, np.percentile(x, [50, 99, 100]) * 0.000001)
print(
    "miss",
    sum(dt > 3e7),
    "late",
    sum(rows[:, 4] - rows[:, 1] > 17e6),
    "progress",
    np.min(np.diff(rows[:, 6:8], axis=0), axis=0),
    "tilt",
    rows[-100:, 36:38].mean(0),
)
