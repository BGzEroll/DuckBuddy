"""整批使用相同扰动，冻结每个版本后评估现场和回坐初态。"""

from transfer_fit import trials, score, Worlds, np, sys

models = [np.load(name) for name in sys.argv[1:]]
batch = np.stack([m["w"] for m in models])
rng = np.random.default_rng(35264)
env = Worlds(len(models) * 48, 302, models[0]["c"])
for key in ["fresh", "land", "natural", "early", "late"]:
    keys = [
        (
            ("land", rng.integers(9, 15))
            if key == "land"
            else (
                int(rng.integers(125, 165) if key == "early" else rng.integers(165, 186))
                if key in ("early", "late")
                else key
            )
        )
        for _ in range(48)
    ]
    cases, v, cmd = trials(rng, keys, True)
    z = env.run(batch, cases, v, cmd)
    _, ok = score(z)
    end = z[:, :, -25:]
    ok &= ((end[:, :, :, 17] - end[:, :, :, 26]) < 30).all(2)
    print(
        key,
        "ok",
        ok.sum(1),
        "contacts",
        (z[:, :, :, 33].max(2) > 0).sum(1),
        "rear",
        (z[:, :, :, 28].min(2) < -35).sum(1),
        flush=True,
    )
