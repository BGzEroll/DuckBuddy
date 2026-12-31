"""用颈部受额外负载时的反馈，训练坐稳附近的局部增益。"""

import sys
from world import Worlds, starts, np

rng = np.random.default_rng(284)
base = np.load(sys.argv[1])
c = base["c"]
seats = base["z"] if "z" in base else np.repeat(starts["seat"][None, None], 6, axis=0)
w = np.pad(base["w"][:, :3], ((0, 0), (0, 1), (0, 0)))
n = 56
env = Worlds(n * 6, 88, c)
indices = [2, 3, 5, 6, 11, 12]
response = np.array([0.24, -0.15, -0.8, -0.18, -0.24, 0.15])
best = -1e9
for it in range(20):
    trials = []
    for j, tau in enumerate([0, 0.10, 0.15, 0.18, 0.22, 0.26]):
        pose = seats[j % len(seats), -1, :30].copy()
        pose[19] = -43 + rng.normal() * 4
        trials.append((pose, [0.0, 0.0, rng.uniform(0.37, 0.43), 7, 2.0, 0.0, 0.0, tau]))
    params = np.repeat(w[None], n, axis=0)
    perturb = response + rng.normal(size=(n, len(indices))) * 0.26 * (1 - it / 24)
    perturb[0] = response
    params[:, -1, 3, indices] = perturb
    z = env.run(params, trials)
    gap = z[:, :, -20:, 28] - z[:, :, -20:, 19]
    cost = np.mean(abs(gap - 61) + np.maximum(0, 57.5 - gap) * 4, axis=2)
    cost += 100 * z[:, :, :, 33].max(2) + 0.1 * np.max(abs(np.diff(z[:, :, :, :14], axis=2)), axis=(2, 3))
    scores = -cost.mean(1)
    elite = np.argsort(-scores)[:6]
    response = perturb[elite].mean(0)
    i = elite[0]
    if scores[i] > best and perturb[i, 2] < 0:
        best = scores[i]
        np.savez(sys.argv[2], c=c, w=params[i], z=seats, score=scores[i])
    print(it, round(scores[i], 2), perturb[i].round(2), gap[i].mean(1).round(1), flush=True)
