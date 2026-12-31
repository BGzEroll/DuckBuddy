"""按独立扰动评估后仰收尾和伸膝，测量值只用于初始化第一拍。"""

import sys
from extension import setup, score
from world import Worlds, starts, np

up, down = (np.load(path) for path in sys.argv[1:3])
x = starts["held"]
rng = np.random.default_rng(int(sys.argv[3]))
cases = []
for i in range(48):
    row = x.copy()
    row[14:28] += rng.normal(size=14) * 0.7
    row[-2:] += rng.normal(size=2) * 0.8
    cases.append((row, [0.0, 0.0, rng.uniform(0.36, 0.44), rng.integers(6, 9), 2.0, 0, 0]))
for rear in [60, 62, 65, 70]:
    env = Worlds(len(cases), 153, down["c"], rear=rear)
    z = env.run(down["w"][None], cases, command=np.radians([r[:14] for r, _ in cases]))[0]
    g = z[:, :, 28]
    r = z[:, :, 29]
    q = z[:, :, 14:28]
    ok = (
        (np.abs(g) < 10)
        & (np.abs(r) < 8)
        & (q[:, :, 3] - q[:, :, 12] > 110)
        & (q[:, :, 6] >= 14)
        & (q[:, :, 6] <= 60)
        & (g - q[:, :, 5] >= 57.5)
        & (np.abs(z[:, :, 30:32]).max(2) < 8)
    )[:, -20:].all(1)
    hit = z[:, :, 33].max(1) > 0
    print("held", rear, (ok & ~hit).sum(), len(cases), "contacts", hit.sum(), flush=True)

env = Worlds(96, 168, up["c"])
for key, ti in [("early", (121, 170)), ("late", (170, 201))]:
    ticks = rng.choice([i for i in range(*ti) if i % 5], size=96)
    c, v, reg = setup(ticks, rng, True)
    z = env.run(up["w"][None], c, v, reg)
    _, ok = score(z)
    print("extension", key, ok.sum(), len(c), flush=True)
