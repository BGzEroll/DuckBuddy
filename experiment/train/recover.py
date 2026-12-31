from world import Worlds, starts, np
import sys

# 输入为扩展前的起立网络，用当前卸力姿态和仿真接管样本初始化局部单元。
d = np.load(sys.argv[1])
x = starts["rump"]
start = x.copy()
start[:14] = [0, 22, -77, 22, 64, -93, 21, 9.93, 0, 1, -22, 77, -8, -6]
end = np.array(
    [
        -2.900390625,
        9.84375,
        -26.806640625,
        62.666015625,
        17.9296875,
        -15.029296875,
        14.326171875,
        -0.439453125,
        -0.439453125,
        0.52734375,
        -12.392578125,
        29.1796875,
        -58.18359375,
        -2.98828125,
        -6.15234375,
        25.576171875,
        -44.384765625,
        63.80859375,
        23.466796875,
        -55.810546875,
        17.841796875,
        5.185546875,
        -3.33984375,
        4.04296875,
        -25.048828125,
        46.93359375,
        -55.8984375,
        -3.515625,
        4.217838287353516,
        -0.34367507696151733,
    ]
)
a = np.linspace(0, 1, 26, endpoint=False)
extra = start + (end - start) * a[:, None]
extra[:, 14:28] = x[14:28] + (end[14:28] - x[14:28]) * a[:, None] ** 1.5
extra = np.vstack([x, extra])
c = np.vstack([d["c"], np.column_stack([extra, np.full(len(extra), -3.0)])])
base = np.pad(d["w"].astype(float), ((0, len(extra)), (0, 0), (0, 0)))
# 近邻向量场初始化。初始关节间隙由正式投影处理。
base[-len(extra) :, 0] = extra[:, :14] + (end - start)[:14] * 0.076
base[-len(extra), 0] = base[-len(extra) + 1, 0]
rng = np.random.default_rng(51572)
N = 52
K = 8
steps = 254
env = Worlds(N * K, steps, c)
elite = base[None]
for it in range(26):
    trials = []
    for j in range(K):
        row = x.copy()
        if j:
            row[14:28] += rng.normal(size=14) * 0.32
            row[:14] = row[14:28]
            row[-2:] += rng.normal(size=2) * 0.6
        trials.append(
            (
                row,
                [
                    0,
                    0,
                    rng.uniform(0.355, 0.44) if j else 0.4,
                    7 if j < 4 else rng.integers(6, 9),
                    1.84,
                    0,
                    0,
                ],
            )
        )
    model = elite[np.arange(N) % len(elite)].copy()
    n = N - len(elite)
    perturb = rng.normal(size=(n, 6, 3, 14)) * [0.35, 0.65, 1, 1, 1, 1, 0.65, 0.4, 0.3, 0.3, 0.65, 1, 1, 1]
    perturb *= np.array([1, 0.08, 0.06])[None, None, :, None] * (4.0 - 0.10 * it)
    t = np.linspace(0, 5, len(extra))
    j = np.minimum(t.astype(int), 4)
    model[len(elite) :, -len(extra) :, :3] += (
        perturb[:, j] + (perturb[:, j + 1] - perturb[:, j]) * (t - j)[None, :, None, None]
    )
    z = env.run(model, trials)
    tilt = np.max(abs(z[:, :, :, 28:30]), axis=3)
    h = z[:, :, :, 32]
    touch = z[:, :, :, 33].max(2) > 0
    ok = (tilt.max(2) < 34) & (tilt[:, :, -24:].max(2) < 12) & (h[:, :, -24:].min(2) > 0.105) & (~touch)
    gap = abs(z[:, :, :75, 5] - z[:, :, :75, 19]).max(2)
    change = abs(np.diff(z[:, :, :65, :14], axis=2)).max((2, 3))
    knees = abs(z[:, :, -1, 3]) + abs(z[:, :, -1, 12])
    reward = (
        ok * 100 - touch * 120 - tilt.max(2) - gap * 1.1 - change * 3 + 0.5 * h.mean(2) * 1000 - knees * 0.3
    )
    mean = reward.mean(1) + reward[:, 0] * 0.15
    rank = np.argsort(-mean)
    i = rank[0]
    print(
        it,
        "ok",
        ok.sum(0),
        "winner",
        ok[i].astype(int),
        "avg",
        mean[i].round(1),
        "gap",
        gap[i].round(0),
        "jump",
        change[i].round(1),
        flush=True,
    )
    np.savez(sys.argv[2], c=c, w=model[i])
    elite = model[rank[:5]]
    elite[-1] = elite.mean(0)
