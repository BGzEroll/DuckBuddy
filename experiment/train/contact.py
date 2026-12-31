"""从已训练的坐姿接管权重出发，同时拟合标称与实测接触。"""

from world import Worlds, starts, np, kp
import json, sys


def support(env):
    m, _ = env.scene
    f = json.load(open("../real2sim/seat.json"))
    m.geom_margin[[26, 76, 29, 79]] = np.asarray(f["support_mm_and_drag"][:4]) * 0.001
    env.m.geom_margin.assign(np.tile(m.geom_margin, (1, 1)).astype("f"))
    gain = kp.copy()
    gain[[1, 10]] = gain[[1, 10]] * np.array(f["scale"]) / 0.4
    env.buffers[1].assign(gain)
    return env


d = np.load(sys.argv[1])
x = starts["rump"]
base = d["w"]
c = d["c"]
rng = np.random.default_rng(371)
n = 52
env = Worlds(n * 5, 300, c)
fitted = support(Worlds(n * 5, 300, c))
top = base[None]
for it in range(22):
    trials = []
    for j in range(5):
        s = x.copy()
        if j:
            s[14:28] += rng.normal(size=14) * 0.32
            s[:14] = s[14:28]
            s[-2:] += rng.normal(size=2) * 0.6
        trials.append(
            (
                s,
                [
                    0,
                    0,
                    rng.uniform(0.36, 0.44) if j else 0.4,
                    [7, 7, 7, 6, 8][j],
                    1.84,
                    0,
                    0,
                ],
            )
        )
    b = top[np.arange(n) % len(top)].copy()
    # 扰动第二脚跟进至伸膝的局部反馈，保持原来的接管和站立单元。
    count = n - len(top)
    noise = rng.normal(size=(count, 6, 3, 14)) * [0.2, 0.5, 1, 1, 1, 1, 0.4, 0.2, 0.2, 0.2, 0.5, 1, 1, 1]
    noise *= np.array([1, 0.075, 0.05])[None, None, :, None] * (2.5 - 0.075 * it)
    t = np.linspace(0, 5, 47)
    ii = np.minimum(t.astype(int), 4)
    b[len(top) :, 82:129, :3] += (
        noise[:, ii] + (noise[:, ii + 1] - noise[:, ii]) * (t - ii)[None, :, None, None]
    )
    z = np.concatenate([env.run(b, trials), fitted.run(b, trials)], axis=1)
    tilt = np.abs(z[:, :, :, 28:30]).max(3)
    hit = z[:, :, :, 33].max(2) > 0
    h = z[:, :, :, 32]
    ok = (tilt.max(2) < 35) & (tilt[:, :, -24:].max(2) < 12) & (h[:, :, -24:].min(2) > 0.106) & ~hit
    score = (
        ok * 140
        - hit * 60
        - tilt.max(2)
        - tilt[:, :, -24:].mean(2)
        - 100 * (h[:, :, -20:].mean(2) < 0.09)
        - np.max(abs(np.diff(z[:, :, :, :14], axis=2)), axis=(2, 3))
    )
    fit = score.mean(1) + 0.12 * (score[:, 0] + score[:, 5])
    ix = np.argsort(-fit)
    i = ix[0]
    print(it, ok.sum(0), ok[i].astype(int), round(fit[i], 2), flush=True)
    np.savez(f"{sys.argv[2]}{it}.npz", c=c, w=b[i])
    top = b[ix[:5]]
    top[-1] = top.mean(0)
