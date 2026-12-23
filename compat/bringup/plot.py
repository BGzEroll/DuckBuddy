#!/usr/bin/env python3
"""Reproduce the charts from offline captures."""

import gzip
import json
import sys
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager, pyplot as plt
import numpy as np

root = Path(sys.argv[1])
for f in font_manager.findSystemFonts():
    if "NotoSansCJKsc" in f:
        font_manager.fontManager.addfont(f)
plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK SC",
        "axes.unicode_minus": False,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.spines.left": False,
        "axes.spines.bottom": False,
        "text.color": "#142c44",
        "axes.titlecolor": "#142c44",
        "axes.labelcolor": "#142c44",
    }
)
fig, axes = plt.subplots(2, 2, figsize=(12, 7.6), layout="constrained")
fig.suptitle("DuckBuddy  /  r16    ·    50 Hz 只读台架与 ARM64 回放", fontsize=18)
for i, axis in enumerate(axes.flat):
    axis.grid(axis="y", color="#dbe2ec")
    axis.set_axisbelow(True)
    axis.tick_params(length=0)
    if i == 3:
        break
    file = root / [".", "second", "third"][i] / "robotd.jsonl.gz"
    with gzip.open(file, "rt") as f:
        next(f)
        samples = [json.loads(line)["sample"] for line in f]
    t = np.array([r["start_ns"] for r in samples])
    x = (t - t[0]) / 1e9
    latency = (np.array([r["finish_ns"] for r in samples]) - t) / 1e6
    axis.plot(x, latency, lw=1.2, color="#1665ad")
    axis.axhline(20, color="#b94819", ls="--")
    axis.set(ylim=(8, 21.5), xlabel="有效反馈时间（s）", ylabel="成功事务（ms）")
    reason = ["超时，接收 0 B", "拒绝无效或过期样本", "RX 溢出，交接未知"][i]
    axis.set_title(f"{i + 1:02}    实机  ·  {len(samples)} 帧", loc="left", fontsize=13)
    axis.text(
        0.03, 0.78, "停测原因    " + reason, transform=axis.transAxes, color="#aa3315"
    )
samples = list(map(json.loads, (root / "replay.jsonl").read_text().splitlines()))
t = np.array([r["t"] for r in samples])
axes[1, 1].plot(
    t - t[0], [r["loop"]["achieved_hz"] for r in samples], lw=1, color="#047764"
)
axes[1, 1].set_title(
    "04    回放  ·  复用第一轮记录，未接入 UART", loc="left", fontsize=13
)
axes[1, 1].set(xlabel="监测时间（s）", ylabel="策略频率（Hz）", ylim=(49.8, 50.2))
fig.savefig(root / "timing.png", dpi=130)
