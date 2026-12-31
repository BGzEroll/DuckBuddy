"""用原 M6 和实发目标做开环预测。逐窗只初始化一次，窗内不使用后续反馈。"""

from pathlib import Path
import argparse, json, sys, time
import numpy as np
from fit import load, current, rmse

train = Path(__file__).resolve().parents[1] / "train"
sys.path.insert(0, str(train))
from world import arr, wp, mw, kp, motor, tensor
from scene import scene, seed, starts, mj


@wp.kernel
def passive(ctrl: arr, fr: arr, p: arr):
    w, j = wp.tid()
    if p[w, 6] == 0.0 or (j != 1 and j != 10):
        ctrl[w, j] = 0.0
        fr[w, 6 + 2 * j] *= p[w, 4]
    else:
        fr[w, 6 + 2 * j] *= p[w, 5]


class Replay:
    def __init__(self, rows, velocity, delay, support=None, shin=3.5, load_g=40):
        m, d = scene(shin, load_g)
        if support is None:
            self.pose = np.stack([seed(m, d, r) for r in rows]).astype("f")
        else:
            self.support = tensor(np.column_stack([support, np.ones(len(rows))]))
            self.pose = np.tile(seed(m, d, rows[0]), (len(rows), 1)).astype("f")
        self.v = np.array(velocity, dtype="f")
        self.friction = np.tile(m.dof_frictionloss, (len(rows), 1)).astype("f")
        n = self.n = len(rows)
        self.m = M = mw.put_model(m, batch_sizes={"dof_frictionloss": n, "geom_margin": n})
        if support is not None:
            # 只估计当前地面支撑下的有效接触间隙。按实测初态重新求根高度，避免初始穿透。
            ids = [26, 76, 29, 79]
            mj.mj_forward(m, d)
            gaps = np.array([mj.mj_geomDistance(m, d, 0, g, 1.0, None) for g in ids])
            self.floor = ids, gaps, m.geom_margin.copy(), self.pose[0, 2]
            self.configure(support)
        self.d = D = mw.make_data(m, nworld=n, naconmax=n * 32, njmax=170)
        self.gains = tensor(kp)
        self.target = wp.zeros((n, 14), dtype=float)
        self.prior = wp.zeros_like(self.target)
        self.cmd = wp.zeros_like(self.target)
        self.opt = tensor([[0, 0, 0.4, k, 0, 0, 0, 0] for k in delay])

        def step():
            for k in range(10):
                wp.launch(
                    motor,
                    (n, 14),
                    [
                        D.qpos,
                        D.qvel,
                        self.opt,
                        M.dof_frictionloss,
                        D.qfrc_actuator,
                        D.qfrc_bias,
                        D.qfrc_constraint,
                        D.dof_frictionadr,
                        D.efc.force,
                        D.ctrl,
                        self.gains,
                        self.target,
                        self.prior,
                        self.cmd,
                        k,
                    ],
                )
                if support is not None:
                    wp.launch(passive, (n, 14), [D.ctrl, M.dof_frictionloss, self.support])
                mw.step(M, D)

        mw.forward(M, D)
        step()
        wp.synchronize()
        with wp.ScopedCapture() as cap:
            step()
        self.graph = cap.graph

    def configure(self, support):
        ids, gaps, base, height = self.floor
        self.fixture = np.column_stack([support, np.ones(len(support))]).astype("f")
        self.support.assign(self.fixture)
        margins = np.tile(base, (self.n, 1))
        margins[:, ids] = support[:, :4] * 0.001
        self.pose[:, 2] = height + 0.0001 - np.min(gaps - margins[:, ids], axis=1)
        self.m.geom_margin.assign(margins.astype("f"))

    def run(self, cmd, prior, targets, scale, settle=False):
        mw.reset_data(self.m, self.d)
        self.d.qpos.assign(self.pose)
        self.d.qvel.assign(self.v)
        self.m.dof_frictionloss.assign(self.friction)
        self.cmd.assign(np.ascontiguousarray(cmd, dtype="f"))
        self.prior.assign(np.ascontiguousarray(prior, dtype="f"))
        gain = kp.copy()
        gain[[1, 10]] *= np.asarray(scale) / 0.4
        self.gains.assign(gain)
        mw.forward(self.m, self.d)
        if settle:
            # 真实记录开始时已在地面静置。模拟先无扭矩落稳，再用虚拟实测位置预填。
            self.fixture[:, 6] = 0.0
            self.support.assign(self.fixture)
            self.target.assign(prior.astype("f"))
            for _ in range(50):
                t = time.perf_counter()
                wp.capture_launch(self.graph)
                wp.synchronize()
                time.sleep(0.2 * (time.perf_counter() - t))
            self.fixture[:, 6] = 1.0
            self.support.assign(self.fixture)
            begin = self.d.qpos.numpy().copy()
            q0 = begin[:, 7::2] + begin[:, 8::2]
            targets = targets - prior + q0
            self.prior.assign(q0.astype("f"))
            self.cmd.assign(q0.astype("f"))
            out = [begin]
        else:
            out = []
        for u in targets:
            t = time.perf_counter()
            self.target.assign(np.ascontiguousarray(u, dtype="f"))
            wp.capture_launch(self.graph)
            out.append(self.d.qpos.numpy().copy())
            time.sleep(0.2 * (time.perf_counter() - t))
        z = np.asarray(out)
        a, b, c, d = z[:, :, 3:7].transpose(2, 0, 1)
        tilt = np.stack(
            [
                np.arcsin(np.clip(2 * (a * c - b * d), -1, 1)),
                np.arctan2(2 * (a * b + c * d), 1 - 2 * (b * b + c * c)),
            ],
            axis=-1,
        )
        return z[:, :, 7::2] + z[:, :, 8::2], tilt, z[:, :, 2]


def seated(fit, profile):
    f, u, q, dt, ma, volts, speed = load("hip.csv")
    r = starts["curl"].copy()
    r[-2:] = [f["pitch"][0], f["roll"][0]]
    rng = np.random.default_rng(418)
    # 两侧小腿和脚底的接触等效量。额外保留未改动的基线。
    lo = np.array([0, 0, 0, 0, 0.7, 0.65])
    hi = np.array([8, 8, 5, 5, 4, 2])
    options = np.vstack(([3.5, 3.5, 0, 0, 1, 1], rng.uniform(lo, hi, (511, 6))))
    if profile is not None:
        options = options[:2]
    n = len(options)
    env = Replay([r] * n, np.zeros((n, 34)), [7] * n, options)
    origin = np.radians(r[14:28])
    target = np.tile(origin, (len(f) - 1, n, 1))
    target[:, :, [1, 10]] += np.radians(u[:-1, None, :])
    actual = np.column_stack((f["pitch"], f["roll"]))[1:]
    pose = np.tile(origin, (n, 1))

    def errors(env, gain, upto, settle):
        pred, angle, height = env.run(pose, pose, target[:upto], gain, settle)
        offset = np.zeros((len(pose), 16))
        if settle:
            offset = np.column_stack([np.degrees(pred[0] - origin), np.degrees(angle[0]) - r[-2:]])
            pred, angle, height = pred[1:], angle[1:], height[1:]
        delta = np.degrees(pred - origin) - offset[None, :, :14]
        hip = delta[:, :, [1, 10]] - q[1 : upto + 1, None]
        body = np.degrees(angle) - actual[:upto, None] - offset[None, :, 14:]
        rest = np.delete(delta, [1, 10], axis=-1)
        return hip, body, rest, height, offset

    if profile is not None:
        options[1] = profile["support_mm_and_drag"]
    for iteration in range(6 if profile is None else 0):
        env.configure(options)
        hip, body, rest, _, offset = errors(env, fit, 110, True)
        score = np.mean(np.concatenate([hip, body], axis=2) ** 2, axis=(0, 2)) + np.mean(rest**2, axis=(0, 2))
        score += 0.04 * np.mean(offset**2, axis=1)
        elite = options[np.argsort(score)[:24]]
        print("fit", iteration, round(float(np.min(score)), 4), elite[0], flush=True)
        options[1:25] = elite
        options[25:] = np.clip(
            elite[rng.integers(24, size=n - 25)]
            + rng.normal(size=(n - 25, len(lo))) * (hi - lo) * (0.14 * 0.63**iteration),
            lo,
            hi,
        )
    options = options[:2]
    if n != 2:
        env = Replay([r] * 2, np.zeros((2, 34)), [7] * 2, options)
    else:
        env.configure(options)
    pose = pose[:2]
    target = target[:, :2]
    for settle, gain in [(False, [0.4, 0.4]), (True, [0.4, 0.4]), (True, fit)]:
        hip, body, rest, height, offset = errors(env, gain, len(target), settle)
        for j in (0, 1):
            print(
                "support",
                settle,
                gain,
                j,
                options[j],
                "initial",
                offset[j, [1, 10, 14, 15]],
                "drift",
                body[19, j],
                "passive rms",
                np.mean(rest[:, j] ** 2) ** 0.5,
            )
            for sl in (slice(0, 110), slice(110, None)):
                print("hip rms", rmse(hip[sl, j]), "body rms", rmse(body[sl, j]))
            np.savetxt(
                "build/"
                + ("settled" if settle else "")
                + ("default" if j == 0 else "support")
                + ("fit" if gain == fit else "original")
                + ".csv",
                np.column_stack([hip[:, j] + q[1:], body[:, j] + actual, height[:, j]]),
                fmt="%.6f",
                delimiter=",",
            )
    np.savetxt(
        "build/support.csv",
        options[1:2],
        delimiter=",",
        header="left_shin_mm,right_shin_mm,left_sole_mm,right_sole_mm,passive_drag,hip_drag",
    )


def history(path, fit):
    h = np.load(path)
    # 留出右脚跟进。左脚阶段先测试本次的小信号比例，并做独立参数扫描。
    origin = np.array([26, 38, 50, 62, 80, 92, 104, 116, 128, 140])
    dt = 9
    windows = np.tile(origin, 3)
    lag = np.repeat([6, 7, 8], len(origin))
    rows = np.degrees(np.column_stack((h["reg"][windows], h["q"][windows], h["angle"][windows])))
    v = np.zeros((len(windows), 34))
    v[:, 3:6] = h["w"][windows]
    v[:, 6::2] = h["v"][windows]
    env = Replay(rows, v, lag)
    seq = windows[None, :] + np.arange(dt)[:, None]
    names = ["model", "small-signal"]
    candidates = [[0.4, 0.4], fit] + [
        [x, y] for x in [0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5] for y in [0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5]
    ]
    scores = []
    for gains in candidates:
        pred, tilt, z = env.run(h["reg"][windows], h["sent"][windows - 1], h["sent"][seq], gains)
        joint = np.degrees(pred - h["q"][seq + 1])
        body = np.degrees(tilt - h["angle"][seq + 1])
        err = np.concatenate((joint[:, :, 1:2], joint[:, :, 10:11], body), axis=2).reshape(
            dt, 3, len(origin), 4
        )
        scores.append(np.mean(err**2, axis=0))
    scores = np.asarray(scores)
    # 仅以左脚窗口的两髋误差选点，右脚和姿态误差用于报告。
    best = np.unravel_index(np.argmin(scores[2:, :, :4, :2].mean((2, 3))), scores[2:].shape[:2])
    for idx, li, name in [(0, 1, names[0]), (1, 1, names[1]), (best[0] + 2, best[1], "left-fit")]:
        print(
            name,
            candidates[idx],
            "delay ms",
            12 + 2 * li,
            "left/right RMSE deg [11,16,pitch,roll]",
            np.sqrt(scores[idx, li, :4].mean(0)),
            np.sqrt(scores[idx, li, 4:].mean(0)),
        )
    x = h["reg"][:, [1, 10]] - h["q"][:, [1, 10]]
    for gain in [[0.4, 0.4], fit]:
        error = current(x, h["v"][:, [1, 10]], h["vin"][:, [1, 10]], gain) - h["ma"][:, [1, 10]]
        print("historical current", gain, "left/right mA", rmse(error[26:80]), rmse(error[80:]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--history")
    parser.add_argument("--profile", type=Path)
    args = parser.parse_args()
    profile = json.loads(args.profile.read_text()) if args.profile else None
    fit = (profile or json.loads(Path("build/hip.json").read_text()))["scale"]
    Path("build").mkdir(exist_ok=True)
    np.set_printoptions(precision=4)
    seated(fit, profile)
    if args.history:
        history(args.history, fit)
