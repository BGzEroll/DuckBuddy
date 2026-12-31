"""观测条件下的局部线性网络，无时钟、相位或动作段输入。"""

import numpy as np


def initialize(name):
    demos = np.loadtxt(name + ".csv", delimiter=",")

    # 示范去噪后按关节空间弧长布置核，避免停留样本挤占网络。
    def blur(x):
        return (np.vstack([x[:1], x[:-1]]) + 2 * x + np.vstack([x[1:], x[-1:]])) / 4

    demos = blur(blur(demos))
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(demos[:, :14], axis=0), axis=1))]
    axis = np.linspace(0, length[-1], round(length[-1] / 5))

    def sample(t):
        return np.array([np.interp(t, length, x) for x in demos.T]).T

    center = sample(axis)
    # 初始向量场。停靠点是吸引子，实际步长、方向及反馈由环境奖励优化。
    lead = np.clip(2.95 * np.interp(axis, length, np.gradient(length)), 5, 21)
    base = sample(axis + lead)[:, :14]
    w = np.stack([base, np.zeros_like(base), np.zeros_like(base)], axis=1)
    if name == "up":
        # 示范局部线性化的俯仰增益初值，按动作空间距离平滑插值。
        for j, scales in {
            2: [0, 1.7, 0.35, 0.2, 0.7],
            11: [0, -1.5, 0, -0.3, -0.7],
            5: [0, 1.35, 0.1, 0.15, 0.5],
            4: [0, -0.25, 0, 0, 1.4],
            13: [0, 0, 0, -0.3, -1.4],
            12: [0, 1, 0, 0, 0.25],
        }.items():
            w[:, 1, j] = np.interp(axis / axis[-1], [0.23, 0.35, 0.62, 0.78, 0.91], scales)
        pickup = blur(np.loadtxt("pickup.csv", delimiter=","))[::2]
        # 第二组实测点头朝上，不能与深垂颈共用一个初态。
        aux = np.zeros((len(pickup), 3, 14))
        aux[:, 0] = np.vstack([pickup[1:, :14], base[30]])
        center = np.vstack([center, pickup])
        w = np.vstack([w, aux])
        # 覆盖折腿但脚掌着地的极深垂颈姿态，给稀疏区补上核。
        rows = np.loadtxt("starts.csv", delimiter=",")
        start = rows[-1]
        anchor = center[np.argmin(np.linalg.norm(center[:, :14] - rows[5, :14], axis=1))]
        # 按角度空间插值初始化，不用时刻或阶段索引推理。
        folded = start.copy()
        folded[:14] = [0, -6, 16, 69, 66, -28, 13, 0, 0, 0, 6, -16, -68, -64]
        folded[14:28] = folded[:14]
        folded[28:] = 0
        extra = np.vstack(
            [np.linspace(start, folded, 22, endpoint=False), np.linspace(folded, anchor, 13, endpoint=False)]
        )
        extra[:, 3] = np.minimum(extra[:, 3], 70)
        extra[:, 12] = np.maximum(extra[:, 12], -70)
        aux = np.zeros((len(extra), 3, 14))
        aux[:, 0] = np.vstack([extra[2:, :14], anchor[:14], anchor[:14]])
        center = np.vstack([center, extra])
        w = np.vstack([w, aux])
    bias = np.zeros(len(center))
    if name == "up":
        bias[-len(extra) :] = -13.0
    return np.column_stack((center, bias)), w


def numpy_action(x, c, w):
    error = x[:30] - c[:, :30]
    score = (
        -(
            np.sum(error[:, :14] ** 2, axis=1)
            + 0.13 * np.sum(error[:, 14:28] ** 2, axis=1)
            + 0.6 * np.sum(error[:, 28:] ** 2, axis=1)
        )
        / 80
        + c[:, 30]
    )
    a = np.exp(score - score.max())
    y = w[:, 0] + w[:, 1] * (error[:, 28:29] + 0.06 * x[30]) + w[:, 2] * (error[:, 29:30] + 0.06 * x[31])
    y += w[:, 3] * max(0, x[19] - x[5])
    return x[:14] + 0.23 * (a @ y / a.sum() - x[:14])
