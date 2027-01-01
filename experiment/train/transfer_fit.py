"""按真实卸力姿态、落座后目标和后仰前的观测训练。采样后全程由网络闭环控制。"""

import sys
from extension import setup, score
from world import Worlds, np, starts, support

fresh = np.loadtxt("loose.csv", delimiter=",")
landings = np.loadtxt("landings.csv", delimiter=",")


def trials(rng, keys, random):
    cases = []
    v = []
    cmd = []
    for key in keys:
        if isinstance(key, int):
            rows, velocity, reg = setup([key], rng, False)
            row = rows[0][0]
            v.append(velocity[0])
            cmd.append(reg[0])
        else:
            row = (
                fresh if key == "fresh" else landings[key[1]] if type(key) == tuple else starts[key]
            ).copy()
            v.append(np.zeros(34))
            cmd.append(np.radians(row[:14]))
        if random:
            row[14:28] += rng.normal(size=14) * 0.65
            row[-2:] += rng.normal(size=2) * 0.9
            if key in ("fresh", "natural"):
                row[:14] = row[14:28]
                cmd[-1] = np.radians(row[:14])
        opt = [0.0, 0.0, 0.4, 7, 0.88, 0, 0]
        if random:
            opt[:4] = [rng.normal() * 0.3, rng.normal() * 0.85, rng.uniform(0.365, 0.435), rng.integers(6, 9)]
        cases.append((row, opt))
    return cases, np.array(v), np.array(cmd)


def run(env, batch, keys, rng):
    cases, vel, cmd = trials(rng, keys, True)
    cases[0] = (fresh, [0.0, 0.0, 0.4, 7, 0.88, 0, 0])
    cmd[0] = np.radians(fresh[:14])
    z = env.run(batch, cases, vel, cmd)
    sc, ok = score(z)
    # 约束早期髋膝变化和后仰前后的踝部跟踪差。计分只在训练端。
    lag = np.abs(z[:, :, :, :14] - z[:, :, :, 14:28])
    sc -= lag[:, :, :, [4, 13]].max((2, 3)) * 0.7
    sc -= lag[:, :, :, 5].max(2) * 0.75
    sc -= np.max(np.maximum(-z[:, :, :, 28] - 16, 0), axis=2) * 2
    return sc, ok, z


if __name__ == "__main__":
    rng = np.random.default_rng(417)
    d = np.load(sys.argv[1])
    c, w = d["c"], d["w"]
    keys = [
        "fresh",
        "fresh",
        "fresh",
        ("land", 0),
        ("land", 1),
        ("land", 5),
        ("land", 7),
        ("land", 8),
        155,
        162,
        165,
        "natural",
    ]
    retune = sys.argv[3:] == ["restart"]
    if retune:
        # CPU 仿真中两种停留时间的实际反馈和上拍发送历史，重置时未记录横滚，中心取零。
        for i, row in enumerate(np.loadtxt("restart.csv", delimiter=",")):
            starts[f"out{i}"] = row
        keys = [
            "fresh",
            "out0",
            "out1",
            "out2",
            "out0",
            "out1",
            ("land", 0),
            ("land", 1),
            ("land", 5),
            ("land", 7),
            155,
            "natural",
        ]
    n = 40
    env = Worlds(n * len(keys), 282, c)
    if retune:
        support(env)
    elite = w[None]
    for it in range(14 if retune else 20):
        b = elite[np.arange(n) % len(elite)].copy()
        m = n - len(elite)
        sections = [(135, 146, 2.9)] if retune else [(0, 15, 2.7), (82, 126, 1.0), (131, 144, 0.45)]
        for start, end, scale in sections:
            noise = rng.normal(size=(m, 5, 3, 14)) * [0.3, 0.5, 1, 1, 1, 1, 0.5, 0.2, 0.2, 0.3, 0.5, 1, 1, 1]
            noise *= np.array([1, 0.065, 0.04])[None, None, :, None] * scale * (1 - 0.035 * it)
            t = np.linspace(0, 4, end - start)
            j = np.minimum(t.astype(int), 3)
            b[len(elite) :, start:end, :3] += (
                noise[:, j] + (noise[:, j + 1] - noise[:, j]) * (t - j)[None, :, None, None]
            )
        sc, ok, z = run(env, b, keys, rng)
        rank = np.argsort(-(sc.mean(1) + sc[:, 0] * 0.15))
        i = rank[0]
        print(it, ok.sum(0), ok[i].astype(int), round(sc[i].mean(), 1), flush=True)
        np.savez(f"{sys.argv[2]}{it}.npz", c=c, w=b[i])
        elite = b[rank[:5]]
        elite[-1] = w
