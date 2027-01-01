"""实机右脚跟进失败起点的策略搜索，每个窗口只提供起始状态。"""

import sys
from extension import setup, score
from world import Worlds, np

samples = np.loadtxt("follow.csv", delimiter=",")
d = np.load(sys.argv[1])
c, w = d["c"], d["w"]
rng = np.random.default_rng(9217)
ticks = [111, 68, 83, 90, 98, 106, 113, 117, 120, 123]
n = 52
env = Worlds(n * len(ticks), 192, c)
elite = w[None]
for it in range(25):
    b = elite[np.arange(n) % len(elite)].copy()
    m = n - len(elite)
    noise = rng.normal(size=(m, 5, 3, 14)) * [0.3, 0.4, 1, 1, 1, 0.75, 0.4, 0.1, 0.1, 0.3, 0.4, 1, 1, 1]
    noise *= np.array([1, 0.095, 0.055])[None, None, :, None] * (4.3 - 0.13 * it)
    t = np.linspace(0, 4, 54)
    j = np.minimum(t.astype(int), 3)
    b[len(elite) :, 52:106, :3] += (
        noise[:, j] + (noise[:, j + 1] - noise[:, j]) * (t - j)[None, :, None, None]
    )
    cases, v, cmd = setup(ticks, rng, it != 0, samples, 60)
    z = env.run(b, cases, v, cmd)
    sc, ok = score(z)
    peak = np.abs(z[:, :, :, 28:30]).max((2, 3))
    back = -z[:, :, :, 28].min(2)
    sc -= 1.3 * back + 0.7 * peak
    sc -= 0.5 * np.abs(z[:, :, :, [4, 13]] - z[:, :, :, [18, 27]]).max((2, 3))
    rank = np.argsort(-(sc.mean(1) + sc[:, 0] * 0.12))
    i = rank[0]
    print(it, ok[0].astype(int), ok.sum(0), ok[i].astype(int), round(sc[i].mean(), 2), flush=True)
    np.savez(f"{sys.argv[2]}{it}.npz", c=c, w=b[i])
    elite = b[rank[:6]]
    elite[-1] = w
