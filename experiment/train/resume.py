"""用实测收颈初段的增量拟合深垂颈但腿已收好的交接样本。"""

import sys
import numpy as np
from network import numpy_action

policy = np.load(sys.argv[1])
c, w = policy["c"], policy["w"]
poses = np.loadtxt("starts.csv", delimiter=",")
demo = np.loadtxt("up.csv", delimiter=",")
# 实机有颈已垂下、双髋仍外展的样本。补齐腿和髋先收好但头未抬的组合。
folded = poses[4, :14].copy()
folded[7:9] = 0
data = []
for row in demo[:22:2]:
    for roll in [0.0, 10.0]:
        q = folded.copy()
        q[5:7] = row[5:7]
        q[1] += roll
        q[10] -= roll
        data.append(np.r_[q, q, 0.0, 0.0])
data = np.array(data)
# 训练附加核逼近干净示范的局部平均增量，保留其它区域已学习的反馈。
delta = np.mean(np.diff(demo[:22, :14], axis=0), axis=0) / 3
delta[:5] = 0
delta[9:] = 0
samples = np.repeat(data, 32, axis=0)
samples += np.random.default_rng(749).normal(size=samples.shape) * 2
samples[:, 14:28] = samples[:, :14]
centers = np.column_stack((data, np.full(len(data), -6.0)))
dist = ((data[None] - samples[:, None]) ** 2) @ np.array([1] * 14 + [0.13] * 14 + [0.6, 0.6])
a = np.exp(-dist / 80)
a /= a.sum(1, keepdims=True)
weights = np.zeros((len(data), 4, 14))
weights[:, 0] = np.linalg.lstsq(a, samples[:, :14] + delta / 0.23, rcond=None)[0]
c = np.vstack((c, centers))
w = np.vstack((w, weights))
for sample in data[:4]:
    print("pickup delta", np.round(numpy_action(np.r_[sample, 0.0, 0.0], c, w) - sample[:14], 2))
np.savez(sys.argv[2], c=c, w=w)
