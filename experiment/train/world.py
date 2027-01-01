import time
import warp as wp
from scene import np, mj, scene, seed, kp, starts
from mujoco.mjx.third_party import mujoco_warp as mw

wp.config.quiet = True
wp.init()
wp.set_device("cuda:0")
arr = wp.array2d(dtype=float)
cube = wp.array3d(dtype=float)
iarr = wp.array2d(dtype=int)
rad = wp.constant(0.017453292519943295)
step = wp.constant(360.0 / 4096.0)


@wp.func
def rounded(x: float):
    return wp.ceil(x / step - 0.5) * step


@wp.func
def fit(x: float, lo: float, hi: float):
    return wp.clamp(x, wp.ceil(lo / step) * step, wp.floor(hi / step) * step)


@wp.func
def knee(h: float, a: float):
    return wp.min(
        64.5 + 0.66 * a,
        wp.min(
            70.0 + wp.min(h + 35.0, 0.0) * 0.45,
            70.0 - wp.max(h + 15.0, 0.0) * 0.24 + wp.max(a - 7.0, 0.0) * 0.3,
        ),
    )


@wp.func
def ankle(h: float, k: float):
    return 42.0 * wp.sin(rad * (-58.0 - h)) + 45.0 * wp.sin(rad * (k - h - 2.0))


@wp.func
def legs(u: arr, w: int, final: bool):
    split = wp.clamp((wp.abs(u[w, 2] + u[w, 11]) - 55.0) / 35.0, 0.0, 1.0)
    tuck = wp.clamp((wp.min(u[w, 3], -u[w, 12]) - 30.0) / 30.0, 0.0, 1.0)
    gap = wp.abs(ankle(u[w, 2], u[w, 3]) - ankle(-u[w, 11], -u[w, 12]))
    apart = wp.clamp((gap - 53.0) / 20.0, 0.0, 1.0) * wp.max(
        1.0 - wp.max(wp.abs(u[w, 0]), wp.abs(u[w, 9])) / 12.0, 0.0
    )
    for m in range(2):
        j = 9 * m
        s = 1.0 - 2.0 * float(m)
        yaw = s * u[w, j]
        roll = s * u[w, j + 1]
        hip = s * u[w, j + 2]
        if not final:
            hip = wp.clamp(hip, -82.0, 65.0)
            a = wp.clamp(s * u[w, j + 4], -18.0, 67.0)
            k = wp.clamp(s * u[w, j + 3], -55.0, 70.0)
            k = rounded(wp.min(k, knee(hip, a)))
            u[w, j + 2] = s * rounded(hip)
            u[w, j + 4] = s * rounded(a)
            u[w, j + 3] = s * wp.min(k, wp.floor(knee(rounded(hip), rounded(a)) / step) * step)
            yaw = wp.clamp(yaw, -19.0, 27.0)
            roll = wp.clamp(roll, -22.0, 22.0)
        lo = -13.0 - 9.0 * wp.max(tuck, apart)
        hi = 14.0 - 0.24 * (hip - 20.0) + 8.0 * wp.clamp(yaw / 15.0, 0.0, 1.0) * split
        roll = wp.where(final, fit(roll, lo, hi), wp.clamp(roll, lo, hi))
        toes = 1.6 * wp.max(roll + 13.0, 0.0) + split * 30.0 + apart * 8.0
        shell = wp.min(wp.max(0.65 * roll - 9.0, 0.17 * hip - 7.0), 0.0)
        lo = wp.max(shell - tuck * 4.0 * wp.clamp(-hip / 20.0, 0.0, 1.0), -toes - tuck * 15.0)
        hi = wp.min(toes, 18.0 + 9.0 * split)
        yaw = wp.where(final, fit(yaw, lo, hi), wp.clamp(yaw, lo, hi))
        u[w, j] = s * rounded(yaw)
        u[w, j + 1] = s * rounded(roll)


@wp.kernel
def sense(qp: arr, dq: arr, prior: arr, opt: arr, x: arr, state: arr, capture: arr):
    w = wp.tid()
    a = qp[w, 3]
    b = qp[w, 4]
    c = qp[w, 5]
    d = qp[w, 6]
    x[w, 28] = wp.asin(wp.clamp(2.0 * (a * c - d * b), -1.0, 1.0)) / rad + opt[w, 0]
    x[w, 29] = wp.atan2(2.0 * (a * b + c * d), 1.0 - 2.0 * (b * b + c * c)) / rad + opt[w, 1]
    x[w, 30] = dq[w, 4] / rad
    x[w, 31] = dq[w, 3] / rad
    for j in range(14):
        x[w, j] = rounded(prior[w, j] / rad)
        x[w, 14 + j] = rounded((qp[w, 7 + 2 * j] + qp[w, 8 + 2 * j]) / rad)

    # 故障观测只在离线压力回合中注入。目标和历史由每个候选独立计算。
    i = int(state[w, 0])
    if i < capture.shape[0]:
        end = float(capture.shape[0])
        fade = wp.where(end > 25.0, 12.0, 9.0)
        blend = opt[w, 9] * wp.clamp((end - float(i)) / fade, 0.0, 1.0)
        for j in range(18):
            x[w, 14 + j] += blend * (capture[i, j] - x[w, 14 + j])
    if opt[w, 11] != 0.0:
        # 保持原目标进入坐姿策略，按真实持有者相同的收颈进度恢复增益。
        opt[w, 10] = wp.clamp(1.0 - (opt[w, 11] - x[w, 5]) / 51.61, 0.0, 1.0)
        if opt[w, 10] <= 0.0:
            opt[w, 11] = 0.0
        return
    if opt[w, 8] < 0.0 and x[w, 19] >= (opt[w, 8] - 65.0) * 0.5:
        opt[w, 8] = 0.0
    if opt[w, 8] > 0.0:
        opt[w, 10] = wp.clamp((x[w, 20] - 35.0) / (opt[w, 8] - 35.0), 0.0, 1.0)
        if opt[w, 10] <= 0.0:
            opt[w, 8] = 0.0


@wp.kernel
def score(x: arr, c: arr, h: arr):
    w, i = wp.tid()
    total = float(0.0)
    for j in range(30):
        v = x[w, j] - c[i, j]
        total += v * v * wp.where(j < 14, 1.0, wp.where(j < 28, 0.13, 0.6))
    h[w, i] = -total / 80.0 + c[i, 30]


@wp.kernel
def output(x: arr, h: arr, c: arr, b: wp.array4d(dtype=float), u: arr):
    w, j = wp.tid()
    high = float(-1.0e9)
    for i in range(h.shape[1]):
        high = wp.max(high, h[w, i])
    s = float(0.0)
    v = float(0.0)
    for i in range(h.shape[1]):
        a = wp.exp(h[w, i] - high)
        s += a
        v += a * (
            b[w, i, 3, j] * wp.max(0.0, x[w, 19] - x[w, 5])
            + b[w, i, 0, j]
            + b[w, i, 1, j] * (x[w, 28] - c[i, 28] + 0.06 * x[w, 30])
            + b[w, i, 2, j] * (x[w, 29] - c[i, 29] + 0.06 * x[w, 31])
        )
    u[w, j] = x[w, j] + 0.23 * (v / s - x[w, j])


@wp.func
def foot(k: float, h: float, a: float, n: float):
    return k - h - 142.0 - wp.clamp((35.0 - n) * 3.0, 0.0, 2.0 * wp.clamp(a - 35.0, 0.0, 25.0))


@wp.kernel
def project(x: arr, u: arr, opt: arr, target: arr, qp: arr, state: arr, log: cube):
    w = wp.tid()
    legs(u, w, False)
    legs(u, w, True)
    nod = rounded(fit(u[w, 6], -45.0, 90.0 - opt[w, 4]))
    u[w, 6] = nod
    bound = wp.max(rounded(-65.0), nod - 105.0)
    for m in range(2):
        j = 9 * m
        s = 1.0 - 2.0 * float(m)
        bound = wp.max(bound, foot(s * u[w, j + 3], s * u[w, j + 2], s * u[w, j + 4], nod + opt[w, 4]))
    if x[w, 5] < bound and x[w, 19] < bound:
        lower = wp.max(x[w, 5], x[w, 19])
        lower = wp.max(
            lower, nod - 105.0 - wp.max(0.0, wp.min(x[w, 6] - 105.0 - x[w, 5], x[w, 20] - 105.0 - x[w, 19]))
        )
        for m in range(2):
            j = 9 * m
            s = 1.0 - 2.0 * float(m)
            now = foot(s * u[w, j + 3], s * u[w, j + 2], s * u[w, j + 4], nod + opt[w, 4])
            old = foot(s * x[w, j + 3], s * x[w, j + 2], s * x[w, j + 4], x[w, 6] + opt[w, 4])
            obs = foot(s * x[w, j + 17], s * x[w, j + 16], s * x[w, j + 18], x[w, 20] + opt[w, 4])
            lower = wp.max(lower, now - wp.max(0.0, wp.min(old - x[w, 5], obs - x[w, 19])))
        bound = lower
    u[w, 5] = fit(u[w, 5], bound, wp.min(rounded(48.0), nod + 20.0))
    yaw = wp.clamp(u[w, 7], -145.0, 145.0)
    roll = wp.clamp(u[w, 8], -9.0, 13.0)
    out = wp.max(wp.abs(x[w, 8]), wp.abs(x[w, 22])) > 3.1
    if wp.abs(yaw) > 10.0:
        roll = wp.clamp(roll, -3.0, 3.0)
        if out:
            yaw = fit(x[w, 7], -10.0, 10.0)
            roll = 0.0
    else:
        if wp.abs(rounded(roll)) > 3.0 or out:
            yaw = fit(yaw, -10.0, 10.0)
        if wp.abs(roll) > 3.0 and wp.max(wp.abs(x[w, 7]), wp.abs(x[w, 21])) > 10.1:
            roll = 0.0
    u[w, 7] = yaw
    u[w, 8] = roll
    t = int(state[w, 0])
    for j in range(14):
        v = rounded(u[w, j])
        if t >= int(opt[w, 5]) and t < int(opt[w, 6]):
            v = x[w, j]
        target[w, j] = v * rad
        log[w, t, j] = v
        log[w, t, j + 14] = x[w, j + 14]
    for j in range(4):
        log[w, t, 28 + j] = x[w, 28 + j]
    log[w, t, 32] = qp[w, 2]
    state[w, 0] += 1.0


@wp.kernel
def motor(
    qp: arr,
    dq: arr,
    opt: arr,
    fr: arr,
    ma: arr,
    bias: arr,
    con: arr,
    adr: iarr,
    force: arr,
    ctrl: arr,
    kp: wp.array(dtype=float),
    target: arr,
    prior: arr,
    cmd: arr,
    num: int,
):
    w, j = wp.tid()
    k = 6 + 2 * j
    vel = dq[w, k]
    obs = qp[w, 7 + 2 * j] + qp[w, 8 + 2 * j]
    goal = wp.where(num < int(opt[w, 3]), prior[w, j], target[w, j])
    if num == 9:
        prior[w, j] = target[w, j]
    sm = cmd[w, j] + wp.clamp(goal - cmd[w, j], -0.03832743, 0.03832743)
    cmd[w, j] = sm
    gain = kp[j]
    if opt.shape[1] > 8:
        if opt[w, 8] < 0.0 and (j == 3 or j == 12 or j == 5 or j == 7 or j == 8):
            gain -= 1.0
        elif opt[w, 8] > 0.0 or opt[w, 11] != 0.0:
            soft = wp.floor(gain * 0.25 + 0.5)
            gain = wp.floor(gain - opt[w, 10] * (gain - soft) + 0.5)
    volts = 7.38 * wp.clamp((sm - obs) * gain * opt[w, 2] * 0.166 * 1.3217387, -0.97, 0.97)
    mot = ma[w, k]
    ext = con[w, k] - bias[w, k]
    if adr[w, k] >= 0:
        ext -= force[w, adr[w, k]]
    ctrl[w, j] = 0.62376112 * wp.clamp((volts - 0.62376112 * vel) / 4.91019156, -1.3, 1.3)
    if j == 5:
        ctrl[w, j] += opt[w, 7]
    st = wp.exp(-wp.pow(wp.abs(vel) / 0.94646569, 1.5220507))
    quad = 0.0
    if mot * ext < 0.0:
        quad = wp.where(wp.abs(ext) < wp.abs(mot), 0.0008854 * ext * ext, 0.00196798 * mot * mot)
    fr[w, k] = (
        0.015803365
        + wp.abs(ext * 0.15822186 - mot * 0.06851344)
        + st * (0.00959006 + wp.abs(ext * 0.07862543 - mot * 0.12202539) + quad)
    )


@wp.kernel
def contacts(
    count: wp.array(dtype=int),
    ids: wp.array(dtype=int),
    pair: wp.array(dtype=wp.vec2i),
    dist: wp.array(dtype=float),
    state: arr,
    log: cube,
    offset: int,
):
    i = wp.tid()
    if i < count[0] and dist[i] <= 0.0:
        a = pair[i][0]
        b = pair[i][1]
        g = wp.max(a, b) - offset
        if wp.min(a, b) == 0 and (g == 49 or g == 56 or g == 58):
            w = ids[i]
            wp.atomic_max(log, w, int(state[w, 0]) - 1, 33, 1.0)


def tensor(x):
    return wp.array(np.ascontiguousarray(x, dtype="f"))


class Worlds:
    def __init__(self, n, steps, c, shin=3.5, load=40, capture=None, rear=None):
        self.rear = rear
        m, d = self.scene = scene(shin, load, rear)
        self.n = n
        self.steps = steps
        self.m = M = mw.put_model(m, batch_sizes={"dof_frictionloss": n})
        self.d = D = mw.make_data(m, nworld=n, naconmax=n * 32, njmax=170)
        self.capture = tensor(np.zeros((1, 18)) if capture is None else capture)
        self.opt = wp.zeros((n, 12), dtype=float)
        self.state = wp.zeros((n, 1), dtype=float)
        self.log = wp.zeros((n, steps, 34), dtype=float)
        self.prior = wp.zeros((n, 14), dtype=float)
        self.cmd = wp.zeros_like(self.prior)
        self.weights = wp.zeros((n, len(c), 4, 14), dtype=float)
        centers = tensor(c)
        gains = tensor(kp)
        x = wp.zeros((n, 32), dtype=float)
        h = wp.zeros((n, len(c)), dtype=float)
        u = wp.zeros_like(self.prior)
        target = wp.zeros_like(u)

        def step():
            wp.launch(sense, n, [D.qpos, D.qvel, self.prior, self.opt, x, self.state, self.capture])
            wp.launch(score, h.shape, [x, centers, h])
            wp.launch(output, u.shape, [x, h, centers, self.weights, u])
            wp.launch(project, n, [x, u, self.opt, target, D.qpos, self.state, self.log])
            for i in range(10):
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
                        gains,
                        target,
                        self.prior,
                        self.cmd,
                        i,
                    ],
                )
                mw.step(M, D)
                wp.launch(
                    contacts,
                    n * 32,
                    [
                        D.nacon,
                        D.contact.worldid,
                        D.contact.geom,
                        D.contact.dist,
                        self.state,
                        self.log,
                        2 if rear is not None else 0,
                    ],
                )

        self.buffers = (centers, gains, x, h, u, target)
        mw.forward(M, D)
        step()
        wp.synchronize()
        with wp.ScopedCapture() as cap:
            step()
        self.graph = cap.graph

    def run(self, params, cases, velocity0=None, command=None):
        p = len(params)
        assert p * len(cases) == self.n
        mw.reset_data(self.m, self.d)
        pose = [seed(*self.scene, row) for row, opt in cases]

        def put(a, v):
            a.assign(np.ascontiguousarray(np.tile(v, (p, 1)), dtype="f"))

        put(self.d.qpos, pose)
        velocity = np.zeros((len(cases), 34))
        for i, (row, _) in enumerate(cases):
            if np.array_equal(row[:14], starts["follow"][:14]):
                # 事故前右脚跟进的 IMU 和编码器速度。平移速度未观测。
                velocity[i, 3:6] = [-0.932944, -0.583224, 1.311069]
                velocity[i, 6::2] = np.radians([0, 0, 35, -18, 0, 0, 18, 0, 0, 0, 18, -110, 0, -40])
        put(self.d.qvel, velocity if velocity0 is None else velocity0)
        options = []
        for row, opt in cases:
            folded = row[19] < -65 and (row[17] > 70 or row[26] < -70) and row[20] < 14
            raised = row[20] + opt[4] > 90
            take = row[20] if raised else (row[19] if folded else 0.0)
            held = self.rear is not None
            options.append(
                list(opt[:8])
                + [0.0] * (8 - len(opt[:8]))
                + [take, opt[8] if len(opt) > 8 else 0.0, float(raised or held), row[5] if held else 0.0]
            )
        put(self.opt, options)
        put(self.prior, [np.radians(row[:14]) for row, opt in cases])
        if command is None:
            command0 = [np.radians(row[:14] if self.rear is not None else row[14:28]) for row, opt in cases]
        else:
            command0 = command
        put(self.cmd, command0)
        self.state.zero_()
        self.log.zero_()
        params = np.pad(params, ((0, 0), (0, 0), (0, 4 - params.shape[2]), (0, 0)))
        self.weights.assign(np.repeat(params, len(cases), axis=0).astype("f"))
        mw.forward(self.m, self.d)
        # 新增轴先由正式库预填，下一拍才有首个网络目标。
        for k in range(10 if command is None else 0):
            wp.launch(
                motor,
                (self.n, 14),
                [
                    self.d.qpos,
                    self.d.qvel,
                    self.opt,
                    self.m.dof_frictionloss,
                    self.d.qfrc_actuator,
                    self.d.qfrc_bias,
                    self.d.qfrc_constraint,
                    self.d.dof_frictionadr,
                    self.d.efc.force,
                    self.d.ctrl,
                    self.buffers[1],
                    self.prior,
                    self.prior,
                    self.cmd,
                    k,
                ],
            )
            mw.step(self.m, self.d)
        wp.synchronize()
        for i in range(self.steps):
            start = time.perf_counter()
            wp.capture_launch(self.graph)
            wp.synchronize()
            time.sleep((time.perf_counter() - start) * 0.20)
        wp.synchronize()
        return self.log.numpy().reshape(p, len(cases), self.steps, -1)


def support(env):
    import json

    m, _ = env.scene
    with open("../real2sim/seat.json") as file:
        f = json.load(file)
    m.geom_margin[[26, 76, 29, 79]] = np.asarray(f["support_mm_and_drag"][:4]) * 0.001
    env.m.geom_margin.assign(np.tile(m.geom_margin, (1, 1)).astype("f"))
    gain = kp.copy()
    gain[[1, 10]] = gain[[1, 10]] * np.array(f["scale"]) / 0.4
    env.buffers[1].assign(gain)
    return env
