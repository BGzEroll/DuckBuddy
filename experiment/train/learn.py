import sys, time, os
from world import Worlds, starts, np
from network import initialize

name = sys.argv[1]
up = name == "up"
steps = int(sys.argv[2])
iterations = int(sys.argv[3])
pop = int(sys.argv[4])
keys = sys.argv[5].split(",")
rng = np.random.default_rng(int(os.getenv("SEED", "117")))
if os.getenv("FROM"):
    training = np.load(os.getenv("FROM"))
    c, base = training["c"], training["w"]
    if base.shape[1] == 3:
        base = np.pad(base, ((0, 0), (0, 1), (0, 0)))

else:
    c, base = initialize(name)

if os.getenv("PRIOR"):
    z = np.load(os.getenv("PRIOR"))["z"]
    for i, row in enumerate(z):
        starts[f"last{i}"] = row[-1, :30].copy()


def cases(scale):
    result = []
    for key in keys:
        recorded = key in ("pressure", "raised_pressure")
        if recorded:
            key = "raised" if key == "raised_pressure" else "folded"
        paused = key.startswith("pause")
        key = key.removeprefix("pause")
        pose = starts[key].copy()
        pose[14:28] += (
            scale * rng.normal(size=14) * [0.5, 0.7, 1.2, 1.5, 2, 0.8, 0.6, 0.5, 0.5, 0.5, 0.7, 1.2, 1.5, 2]
        )
        pose[-2:] += scale * rng.normal(size=2)
        if key in ("natural", "deep", "low", "curl", "folded", "raised", "rump"):
            pose[:14] = pose[14:28]
        opt = [
            *rng.normal(size=2) * 0.7 * scale,
            0.4 + scale * rng.uniform(-0.035, 0.035),
            round(7 + scale * rng.uniform(-1.2, 1.2)),
            2.0,
            0,
            0,
        ]
        if paused:
            opt[5] = rng.integers(50, 145) if up else rng.integers(8, 36)
            opt[6] = opt[5] + rng.integers(3, 10)
        if recorded:
            opt[4] = 1.05 if key == "raised" else 0.26
            opt.extend([0.0, rng.uniform(0.3, 1.0)])
        result.append((pose, opt))
    return result


def reward(z):
    q = z[:, :, :, 14:28]
    u = z[:, :, :, :14]
    tilt = np.abs(z[:, :, :, 28:30])
    speed = np.abs(z[:, :, :, 30:32])
    h = z[:, :, :, 32]
    endpoint = starts["stand" if up else "seat"][14:28]
    distance = np.mean(np.abs(q - endpoint), axis=3)
    low = z[:, :, :, 28] - q[:, :, :, 5]
    good = (np.max(tilt, axis=3) < 12) & (distance < 9)
    if up:
        good &= (h > 0.106) & (q[:, :, :, 3] - q[:, :, :, 12] < 30)
    else:
        good &= (h < 0.072) & (low >= 57.5) & (q[:, :, :, 6] >= 14) & (q[:, :, :, 6] <= 60)
    impact = z[:, :, :, 33].max(2) > 0
    tail = slice(-30, None)
    ok = (
        ~impact
        & good[:, :, tail].all(2)
        & (np.max(tilt, axis=(2, 3)) < 35)
        & (speed[:, :, tail].max((2, 3)) < 20)
    )
    loss = distance + 0.5 * tilt.sum(3) + 0.024 * speed.sum(3) + 0.08 * np.abs(q - u).mean(3)
    loss += 200 * np.abs(h - (0.115 if up else 0.062))
    if not up:
        loss += np.maximum(0, 58 - low) * 0.25
    total = (
        30 * ok
        + 12 * good.mean(2)
        - loss.mean(2)
        - 1.2 * loss[:, :, tail].mean(2)
        - 0.7 * np.max(tilt, axis=(2, 3))
    )
    if up:
        # 奖励在观测空间接近站姿，避免未离座靠静止得分。
        upright = np.clip(1 - (tilt.max(3) - 15) / 22, 0, 1)
        progress = (
            np.clip((h - 0.066) / 0.046, 0, 1) * 120 + q[:, :, :, 4] - q[:, :, :, 13] + q[:, :, :, 2] + 25
        )
        total = (
            total * 0.25 + np.max(progress * upright, axis=2) + np.mean(progress * upright, axis=2) + 80 * ok
        )
        total -= 15 * (np.max(tilt, axis=(2, 3)) > 42)
    if os.getenv("EXTRA"):
        total = (
            100 * ok
            + 50 * good.mean(2)
            - 0.5 * loss.mean(2)
            - 1.5 * loss[:, :, tail].mean(2)
            - np.max(tilt, axis=(2, 3))
        )
    total -= 0.4 * np.max(abs(np.diff(u, axis=2)), axis=(2, 3))
    total -= impact * 100
    total -= 0.15 * np.max(abs(np.diff(u, axis=2)), axis=(2, 3)) ** 2
    if os.getenv("ROBUST"):
        # 一组控制器共用相同的扰动样本，按终态、最差倾角和撞地分布选择。
        peak = tilt.max((2, 3))
        total = (
            100 * ok
            + 20 * good.mean(2)
            - 0.4 * loss.mean(2)
            - loss[:, :, tail].mean(2)
            - peak * 0.5
            - 65 * impact
        )
        total -= np.max(abs(np.diff(u, axis=2)), axis=(2, 3)) * 0.8
        total -= 120 * (h[:, :, tail].mean(2) < (0.085 if up else 0.05))
        if os.getenv("ANCHOR"):
            total[:, 0] *= 2
    if "pressure" in keys:
        # 实机失败段中颈部滞后，同时双踝目标过早收回。只用于训练评分。
        for i, key in enumerate(keys):
            if key in ("pressure", "folded"):
                gap = np.max(abs(q[:, i, :, 5] - u[:, i, :, 5]), axis=1)
                support = np.min(np.minimum(u[:, i, :26, 4], -u[:, i, :26, 13]), axis=1)
                total[:, i] -= gap + 2 * np.maximum(0, 25 - support)
    return np.nan_to_num(total, nan=-500), ok


def noise(count, sigma):
    groups = int(os.getenv("GROUPS_N", "9"))
    z = rng.normal(size=(count, groups, 3, 14)) * [1, 1, 1, 1, 1, 1, 0.5, 0.2, 0.2, 1, 1, 1, 1, 1]
    z *= np.array([1, 0.082, 0.06])[None, None, :, None] * sigma
    j = np.linspace(0, groups - 1, len(c))
    i = np.minimum(j.astype(int), groups - 2)
    noise = z[:, i] + (z[:, i + 1] - z[:, i]) * (j - i)[None, :, None, None]
    if os.getenv("EXTRA"):
        noise[:, c[:, 30] == 0] = 0
    if os.getenv("FOCUS"):
        noise[:, c[:, 30] != 0] = 0
    if os.getenv("LOCAL"):
        # 在交接失配的观测附近只更新高响应单元。
        portion = np.zeros(len(c))
        for key in os.getenv("LOCAL").split(","):
            row = starts[key]
            dist = np.linalg.norm(c[:, :14] - row[:14], axis=1)
            portion = np.maximum(portion, np.exp(-(dist**2) / (2 * 24**2)))
        noise *= portion[None, :, None, None]
    return np.pad(noise, ((0, 0), (0, 0), (0, base.shape[1] - 3), (0, 0)))


capture = None
if "pressure" in keys or "raised_pressure" in keys:
    if "pressure" in keys and "raised_pressure" in keys:
        sys.exit("一次批次只能选一种实测反馈，避免将两组不同姿态混用")
    raised = "raised_pressure" in keys
    capture = np.loadtxt("raised.csv" if raised else "capture.csv", delimiter=",")[
        1 : 54 if raised else 26, [*range(14), 28, 29, 31, 30]
    ]
env = Worlds(len(keys) * pop, steps, c, capture=capture)
print("worlds", env.n, "kernels", len(c), flush=True)
top = np.array([base])
best = -1e6
for t in range(iterations):
    start = time.monotonic()
    batch = top[np.arange(pop) % len(top)].copy()
    batch[len(top) :] += noise(pop - len(top), float(os.getenv("NOISE", "4")) * (1 - 0.6 * t / iterations))
    trials = cases(float(os.getenv("SCALE", "0")) * (t != 0 or "ANCHOR" in os.environ))
    if os.getenv("ANCHOR"):
        trials[0] = cases(0)[0]
    z = env.run(batch, trials)
    score, ok = reward(z)
    fitness = score.mean(axis=1) + 0.05 * score.min(axis=1)
    rank = np.argsort(-fitness)
    j = rank[0]
    print(
        t,
        "sec",
        round(time.monotonic() - start, 2),
        "ok",
        ok.sum(0),
        "best",
        fitness[j].round(1),
        score[j].round(1),
        "parent",
        score[0].round(1),
        flush=True,
    )
    path = os.getenv("OUT", name)
    if fitness[j] > best:
        best = fitness[j]
        np.savez(path + ".npz", c=c, w=batch[j], z=z[j], score=score[j])
    if t == 0:
        np.save(path + ".baseline.npy", z[0])
    np.savez(path + ".last.npz", c=c, w=batch[j], z=z[j], score=score[j])
    if os.getenv("POOL") and t % 4 == 3:
        np.savez(path + "-%02d.npz" % t, c=c, w=batch[j], z=z[j], score=score[j])
    top = batch[rank[: max(2, pop // 12)]]
    if os.getenv("ROBUST"):
        top = np.concatenate((top, [base]))
    if pop >= 12:
        top[-2 if os.getenv("ROBUST") else -1] = top.mean(axis=0)
