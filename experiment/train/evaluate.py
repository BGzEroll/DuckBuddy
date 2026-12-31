"""冻结权重后单独生成评估工况，训练期间不根据这里的单个初态调参。"""

from scene import s
from world import Worlds, starts, wp, np
import sys, os


def sweep(name, archive, rng, n, shin, load):
    model = np.load(archive)
    up = name == "up"
    steps = 370 if up else 245
    keys = (
        ["natural", "deep", "low", "return", "half", "follow", "curl", "paused"]
        if up
        else ["stand", "upright", "return", "rear", "paused"]
    )
    transfer = np.loadtxt("handoff.csv", delimiter=",")
    origins = transfer[3:] if up else transfer[:3]
    trials = []
    for key in keys:
        for i in range(n):
            row = (
                origins[i % 3]
                if key == "return"
                else starts["natural" if up else "stand"] if key == "paused" else starts[key]
            ).copy()
            row[14:28] += rng.normal(size=14) * [
                0.4,
                0.6,
                0.9,
                1.0,
                2.5,
                1.0,
                1.0,
                0.5,
                0.5,
                0.4,
                0.6,
                0.9,
                1.0,
                2.5,
            ]
            row[-2:] += rng.normal(size=2)
            if key in ("natural", "deep", "low", "curl") or (up and key == "paused"):
                row[14:28] = np.clip(
                    row[14:28], (2048 - s.bounds[1]) * 360 / 4096, (2048 - s.bounds[0]) * 360 / 4096
                )
                row[:14] = row[14:28]
            t = rng.integers(50, 150) if up else rng.integers(8, 45)
            trials.append(
                (
                    row,
                    [
                        *rng.uniform(-0.7, 0.7, 2),
                        rng.uniform(0.37, 0.43),
                        rng.integers(6, 9),
                        rng.uniform(0, 5),
                        t,
                        t + (rng.integers(3, 11) if key == "paused" else 0),
                    ],
                )
            )
    c = model["c"]
    env = Worlds(len(trials), steps, np.pad(c, ((0, 0), (0, 31 - c.shape[1]))), shin, load)
    a = env.run(model["w"][None], trials)[0]
    if os.getenv("OUT"):
        np.save(os.environ["OUT"] + "-" + name + ".npy", a)
    for key, b in zip(keys, np.split(a, len(keys))):
        end = b[:, -30:]
        angle = b[:, :, 28:30]
        fall = np.any(abs(angle) > 35, axis=(1, 2))
        hit = b[:, :, 33].max(1) > 0
        stable = np.all(abs(end[:, :, 28:30]) < 12, axis=(1, 2)) & (
            np.max(abs(end[:, :, 30:32]), axis=(1, 2)) < 20
        )
        if up:
            arrived = (end[:, :, 32] > 0.106) & (end[:, :, 17] - end[:, :, 26] < 30)
        else:
            arrived = (
                (end[:, :, 32] < 0.072)
                & (end[:, :, 28] - end[:, :, 19] >= 57.5)
                & (end[:, :, 20] >= 14)
                & (end[:, :, 20] <= 60)
                & (end[:, :, 17] - end[:, :, 26] > 110)
            )
        reached = arrived.all(1) & stable & ~fall
        print(
            name,
            key,
            n,
            "ok",
            (reached & ~hit).sum(),
            "reached",
            reached.sum(),
            "hit",
            hit.sum(),
            "fall",
            fall.sum(),
            "front",
            (angle[:, :, 0].max(1) > 35).sum(),
            "rear",
            (angle[:, :, 0].min(1) < -35).sum(),
            flush=True,
        )
    del env
    wp.synchronize()


if __name__ == "__main__":
    rng = np.random.default_rng(int(sys.argv[3]))
    for name, a in [("up", 1), ("down", 2)]:
        sweep(name, sys.argv[a], rng, int(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6]))
