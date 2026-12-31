"""在自然垂颈样本邻域重新搜索初始动作，并记录无头壳触地的候选数量。"""

import sys
import numpy as np
from world import Worlds, starts

rng = np.random.default_rng(417)
policy = np.load(sys.argv[1])
c = policy["c"]
base = policy["w"]
cases = [(starts[name], [0, 0, 0.4, 7, 2.0, 0, 0]) for name in ["deep", "low"]]
n = 512
env = Worlds(2 * n, 28, c)
mask = np.array([np.exp(-np.sum((c[:, :14] - row[:14]) ** 2, axis=1) / 1800) for row, opt in cases])
elite = np.zeros((1, 2, 14))
best = -1e9
for i in range(12):
    delta = elite[np.arange(n) % len(elite)].copy()
    delta[len(elite) :] += rng.normal(size=(n - len(elite), 2, 14)) * (15 - i * 0.75)
    batch = np.repeat(base[None], n, axis=0)
    batch[:, :, 0] += np.einsum("bcj,cu->buj", delta, mask)
    y = env.run(batch, cases)
    contact = y[:, :, :, 33].sum(2)
    peak = np.max(abs(np.diff(y[:, :, :, :14], axis=2)), axis=(2, 3))
    tilt = abs(y[:, :, :, 28:30]).max((2, 3))
    score = (100 * (contact == 0) - contact - 1.5 * peak - tilt).mean(1)
    order = np.argsort(-score)
    elite = delta[order[:24]]
    if score.max() > best:
        best = score.max()
        np.savez(sys.argv[2], c=c, w=batch[order[0]])
    print(i, "no contact", (contact == 0).sum(0), "best", contact[order[0]], peak[order[0]], flush=True)
# 快速搜索之后只保留局部响应，避免改变后续的接回行为。
tuned = np.load(sys.argv[2])["w"]
params = []
for width in [2, 4, 6, 9, 12]:
    for ratio in [0.55, 0.7, 0.85, 1.0, 1.1, 1.2]:
        weights = base.copy()
        weights[:width] += ratio * (tuned[:width] - base[:width])
        weights[:width, 0, 0] = base[:width, 0, 0]
        params.append(weights)
tests = []
for k in range(16):
    r = starts["deep"].copy()
    r[14:28] += rng.normal(size=14) * 0.8 * (k != 0)
    r[:14] = r[14:28]
    r[-2:] += rng.normal(size=2) * 0.9 * (k != 0)
    tests.append((r, [0, 0, rng.uniform(0.37, 0.43) if k else 0.4, 7, 2, 0, 0]))
env = Worlds(len(tests) * len(params), 330, c)
z = env.run(np.array(params), tests)
ok = (
    (z[:, :, -30:, 32].min(2) > 0.106)
    & (abs(z[:, :, -30:, 28:30]).max((2, 3)) < 12)
    & (z[:, :, :, 33].max(2) == 0)
    & (abs(z[:, :, :, 28:30]).max((2, 3)) < 35)
)
for i in np.argsort(-ok.sum(1))[:5]:
    print("candidate", i, ok[i].sum(), ok[i, 0], abs(np.diff(z[i, 0, :, :14], axis=0)).max())
    np.savez(sys.argv[2].replace(".npz", str(i) + ".npz"), c=c, w=params[i])
