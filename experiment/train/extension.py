"""从伸膝前实测状态启动独立闭环，既不回放后续目标也不向网络输入拍号。"""

import sys
from world import Worlds, np

samples = np.loadtxt("extension.csv", delimiter=",")


def setup(ticks, rng, scale, data=samples, first=121):
    cases = []
    velocity = []
    for i, k in enumerate(ticks):
        row = data[k - first]
        x = row[:30].copy()
        vel = np.zeros(34)
        vel[3:6] = np.radians(row[30:33])
        vel[6::2] = np.radians(row[33:47])
        if scale and i != 0:
            x[-2:] += rng.normal(size=2) * 0.9
            x[14:28] += rng.normal(size=14) * 0.4
            vel[:2] = rng.uniform(-0.04, 0.04, size=2)
        cases.append(
            (
                x,
                [
                    0.0,
                    0.0,
                    rng.uniform(0.37, 0.43) if i and scale else 0.4,
                    7 if i == 0 or not scale else rng.integers(6, 9),
                    2.0,
                    0,
                    0,
                ],
            )
        )
        velocity.append(vel)
    return cases, np.array(velocity), np.radians(data[np.asarray(ticks) - first, 47:])


def score(z):
    h = z[:, :, :, 32]
    tilt = abs(z[:, :, :, 28:30])
    hit = z[:, :, :, 33].max(2) > 0
    tail = tilt[:, :, -20:].max((2, 3))
    peak = tilt.max((2, 3))
    ok = (h[:, :, -20:].min(2) > 0.105) & (tail < 12) & ~hit & (peak < 35)
    jump = np.max(abs(np.diff(z[:, :, :, :14], axis=2)), axis=(2, 3))
    sc = (
        ok * 120
        - 80 * hit
        - 1.3 * peak
        - 0.4 * tail
        - 100 * (h[:, :, -20:].mean(2) < 0.095)
        + 250 * h.mean(2)
        - 0.8 * jump
    )
    sc -= np.max(abs(z[:, :, :, :14] - z[:, :, :, 14:28]), axis=(2, 3)) * 0.5
    return sc, ok


def train(path, out):
    d = np.load(path)
    c, base = d["c"], d["w"]
    rng = np.random.default_rng(1737)
    ticks = [155, 125, 130, 135, 140, 145, 150, 160, 165]
    n = 64
    env = Worlds(n * len(ticks), 168, c)
    top = base[None]
    for it in range(26):
        batch = top[np.arange(n) % len(top)].copy()
        m = n - len(top)
        z = rng.normal(size=(m, 5, 3, 14)) * [0.1, 0.5, 1, 1, 1, 1, 0.35, 0.2, 0.2, 0.1, 0.5, 1, 1, 1]
        z *= np.array([1, 0.11, 0.07])[None, None, :, None] * (5.2 - 0.115 * it)
        t = np.linspace(0, 4, 56)
        ii = np.minimum(t.astype(int), 3)
        batch[len(top) :, 72:128, :3] += z[:, ii] + (z[:, ii + 1] - z[:, ii]) * (t - ii)[None, :, None, None]
        cases, v, reg = setup(ticks, rng, it != 0)
        y = env.run(batch, cases, v, reg)
        sc, ok = score(y)
        fit = sc.mean(1) + sc[:, 0] * 0.1
        rank = np.argsort(-fit)
        i = rank[0]
        print(
            it,
            "parent",
            ok[0].astype(int),
            "ok",
            ok.sum(0),
            "best",
            fit[i].round(1),
            ok[i].astype(int),
            flush=True,
        )
        np.savez(f"{out}{it}.npz", c=c, w=batch[i])
        top = batch[rank[:6]]
        top[-1] = top.mean(0)


def evaluate(paths):
    models = [np.load(path) for path in paths]
    c = models[0]["c"]
    for d in models:
        np.testing.assert_allclose(c, d["c"], atol=0.0001)
    params = np.stack([d["w"] for d in models])
    env = Worlds(len(models) * 30, 168, c)
    counts = np.zeros((len(models), 2), dtype=int)
    for trial in range(3):
        rng = np.random.default_rng(73 + trial)
        ticks = np.r_[
            rng.choice([i for i in range(121, 170) if i % 5], size=20, replace=False),
            rng.choice(range(170, 201), size=10, replace=False),
        ]
        cases, v, reg = setup(ticks, rng, True)
        _, ok = score(env.run(params, cases, v, reg))
        counts[:, 0] += ok[:, :20].sum(1)
        counts[:, 1] += ok[:, 20:].sum(1)
    for path, (early, late) in zip(paths, counts):
        print(path, early, "/60", late, "/30")


if __name__ == "__main__":
    if sys.argv[1] == "train":
        train(*sys.argv[2:])
    else:
        evaluate(sys.argv[2:])
