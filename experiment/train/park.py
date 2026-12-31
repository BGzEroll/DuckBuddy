"""以带力后仰的实测位置和已发目标训练坐稳动作。"""

import sys
from world import Worlds, np, starts

d = np.load(sys.argv[1])
x = starts["held"]


# 在原下坐策略上新增后仰样本，继续训练时只修正最初接回的邻域。
def extend(d):
    # 非卸力初态，网络沿着低位稳定样本的邻域开始学习
    end = starts["seat"].copy()
    mid = np.array([0, 0, -23, 66, 6, -17, 24, 0, 0, 0, 0, 23, -66, -6])
    extra = np.linspace(x, end, 24, endpoint=False)
    extra[:12, :14] = np.linspace(x[:14], mid, 12, endpoint=False)
    extra[12:, :14] = np.linspace(mid, end[:14], 12, endpoint=False)
    # 该区域在实际下坐示范之外
    c = np.vstack([d["c"], np.column_stack((extra, np.full(len(extra), 1.0)))])
    we = np.zeros((len(extra), 4, 14))
    we[:, 0] = np.vstack([extra[2:, :14], end[:14], end[:14]])
    base = np.vstack([d["w"], we])
    return c, base


refine = sys.argv[3:] == ["refine"]
if refine:
    c, base = d["c"], d["w"]
else:
    c, base = extend(d)
width = 10 if refine else 24
rng = np.random.default_rng(772)
n = 56
env = Worlds(n * 8, 153, c, rear=60 if refine else 65)
elite = base[None]
for it in range(15 if refine else 21):
    cases = []
    for j in range(8):
        row = x.copy()
        if j:
            row[14:28] += rng.normal(size=14) * 1.4
            row[-2:] += rng.normal(size=2) * 1.6
        cases.append(
            (
                row,
                [0.0, 0.0, rng.uniform(0.36, 0.44) if j else 0.4, rng.integers(6, 9) if j else 7, 2.0, 0, 0],
            )
        )
    b = elite[np.arange(n) % len(elite)].copy()
    m = n - len(elite)
    noise = rng.normal(size=(m, 6, 3, 14)) * [0.4, 0.65, 1, 1, 1, 1, 0.8, 0.3, 0.2, 0.4, 0.65, 1, 1, 1]
    noise *= np.array([1.0, 0.045, 0.04])[None, None, :, None] * (
        (5.8 - 0.27 * it) if refine else (4.7 - 3.7 * it / 30)
    )
    t = np.linspace(0, 5, width)
    j = np.minimum(t.astype(int), 4)
    b[len(elite) :, len(c) - 24 : len(c) - 24 + width, :3] += (
        noise[:, j] + (noise[:, j + 1] - noise[:, j]) * (t - j)[None, :, None, None]
    )
    z = env.run(b, cases, command=np.radians([row[:14] for row, _ in cases]) if refine else None)
    g = z[:, :, :, 28]
    roll = z[:, :, :, 29]
    q = z[:, :, :, 14:28]
    reach = g - q[:, :, :, 5]
    impact = z[:, :, :, 33].max(2) > 0
    stable = (
        (abs(g) < 10)
        & (abs(roll) < 8)
        & (q[:, :, :, 3] - q[:, :, :, 12] > 110)
        & (q[:, :, :, 6] >= 14)
        & (q[:, :, :, 6] <= 60)
        & (reach >= 57.5)
        & (np.max(abs(z[:, :, :, 30:32]), axis=3) < 8)
    )
    ok = stable[:, :, -20:].all(2) & ~impact
    jump = np.max(abs(np.diff(z[:, :, :, :14], axis=2)), (2, 3))
    initial = abs(z[:, :, 0, :14] - x[:14]).max(2)
    gap = np.abs(z[:, :, :, :14] - q).max((2, 3))
    high = np.maximum(0, 58 - reach[:, :, -16:]).mean(2)
    sc = (
        85 * ok
        + 40 * stable.mean(2)
        - 100 * impact
        - 1.8 * abs(g[:, :, -15:]).mean(2)
        - abs(roll).max(2)
        - high * 0.9
        - 2 * jump
        - 3 * initial
        - 0.4 * gap
    )
    sc -= np.maximum(0, -44 - g).max(2) * 4
    fit = sc.mean(1) + 0.15 * sc[:, 0]
    rank = np.argsort(-fit)
    i = rank[0]
    print(
        it,
        ok.sum(0),
        round(fit[i], 1),
        ok[i].astype(int),
        np.round([jump[i, 0], initial[i, 0], gap[i, 0], g[i, 0, -1], reach[i, 0, -1]], 1),
        flush=True,
    )
    # 部署前取消对新增邻域的训练偏置，普通坐姿同权参与选择。
    centers = c.copy()
    centers[-24:, 30] = 0
    np.savez(f"{sys.argv[2]}{it}.npz", c=centers, w=b[i])
    elite = b[rank[:5]]
    elite[-1] = elite.mean(0)
