"""仅辨识坐姿触地时的双髋响应。前向模拟期间不回灌实测角。"""

import argparse, json, time
from pathlib import Path
import numpy as np
import warp as wp

wp.config.quiet = True

unit = 360 / 4096
split = 111
actors = [11, 16]
arr = wp.array2d(dtype=float)


@wp.kernel
def search(settings: arr, u: arr, q: arr, dt: wp.array(dtype=float), cost: arr):
    i, j = wp.tid()
    c = settings[i, 0]
    stick = settings[i, 1]
    tau = settings[i, 2]
    y = float(0.0)
    loss = float(0.0)
    for k in range(1, q.shape[0]):
        force = c * u[k - 1, j] - y
        y += (1.0 - wp.exp(-dt[k] / tau)) * (force - wp.clamp(force, -stick, stick))
        loss += (y - q[k, j]) * (y - q[k, j])
    cost[i, j] = loss


def simulate(u, dt, params):
    # 负载顺应性与静摩擦的低速等效模型，参数单位为比例、度、秒。
    c, stick, tau = params.T
    y = np.zeros_like(u)
    for k in range(1, len(u)):
        force = c * u[k - 1] - y[k - 1]
        y[k] = y[k - 1] + (1 - np.exp(-dt[k] / tau)) * (force - np.clip(force, -stick, stick))
    return y


def fit(u, q, dt):
    wp.init()
    wp.set_device("cuda:0")
    axes = [np.linspace(0.01, 0.6, 119), np.linspace(0, 0.7, 71), np.geomspace(0.01, 0.5, 36)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3).astype("f")
    targets = wp.array(u[:split].astype("f"))
    measured = wp.array(q[:split].astype("f"))
    elapsed = wp.array(dt[:split].astype("f"))
    cost = wp.empty((len(grid), 2), dtype=float)
    start = time.perf_counter()
    wp.launch(search, cost.shape, [wp.array(grid), targets, measured, elapsed, cost])
    result = grid[cost.numpy().argmin(0)].astype(float)
    print(
        "GPU",
        wp.get_device().name,
        len(grid),
        "candidates per axis",
        round(time.perf_counter() - start, 3),
        "s",
    )
    return result


def load(path):
    f = np.genfromtxt(path, delimiter=",", names=True)

    def pair(k):
        return np.column_stack([f[k + str(i)] for i in actors])

    u = (pair("sent")[0] - pair("sent")) * unit
    q = (pair("q")[0] - pair("q")) * unit
    dt = np.diff(f["t_us"], prepend=0) * 1e-6
    assert np.array_equal(pair("reg")[1:], pair("sent")[:-1])
    return f, u, q, dt, pair("mA"), pair("V"), pair("speed")


def current(error, velocity, volts, scale):
    # 与 M6 相同的 Kp、反电动势与绕组电阻，角差输入 rad，返回 mA。
    pwm = np.clip(error * 8 * 0.166 * 1.3217387 * scale, -0.97, 0.97)
    return (pwm * volts - velocity * 0.62376112) * 1000 / 4.91019156


def rmse(err):
    return np.sqrt(np.mean(err**2, axis=0))


def report(file, out):
    f, u, q, dt, ma, volts, speed = load(file)
    params = fit(u, q, dt)
    y = simulate(u, dt, params)
    prev = np.vstack([u[0], u[:-1]])
    train = slice(1, split)
    valid = slice(split, None)
    # 静态小信号斜率。速度码多数为零，只用静止采样拟合，验证保留全部样本。
    x = current(np.radians(prev - q), 0, volts, 1.0)
    scale = []
    for i in range(2):
        idx = np.where(speed[train, i] == 0)[0] + 1
        scale.append(float(np.dot(x[idx, i], ma[idx, i]) / np.dot(x[idx, i], x[idx, i])))
    result = {"id": actors, "kp": 8, "scale": scale, "compliance_stick_deg_tau_s": params.tolist()}
    print(result)
    print("holdout last position baseline", rmse(q[valid] - q[split - 1]))
    base = current(np.radians(prev - q), speed, volts, 0.4)
    estimate = current(np.radians(prev - q), speed, volts, scale)
    predicted = current(
        np.radians(prev - y), np.radians(np.gradient(y, f["t_us"] * 1.0e-6, axis=0)), volts, scale
    )
    for name, group in [("train", train), ("holdout", valid)]:
        print(
            name,
            "q initial / model",
            rmse(q[group]),
            rmse((y - q)[group]),
            "peak",
            np.max(abs(y[group] - q[group]), axis=0),
        )
        print(
            name,
            "current M6 / corrected / forward",
            *[rmse((a - ma)[group]) for a in (base, estimate, predicted)]
        )
    out.mkdir(parents=True, exist_ok=True)
    (out / "hip.json").write_text(json.dumps(result, indent=2) + "\n")
    np.savetxt(
        out / "check.csv",
        np.column_stack([f["t_us"] * 1e-6, u, q, y, ma, base, estimate, predicted]),
        delimiter=",",
        fmt="%.7g",
        comments="",
        header="t,cmd11,cmd16,q11,q16,fit11,fit16,mA11,mA16,old11,old16,corrected11,corrected16,pred11,pred16",
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--file", type=Path, default=Path("hip.csv"))
    p.add_argument("--out", type=Path, default=Path("build"))
    args = p.parse_args()
    report(args.file, args.out)
