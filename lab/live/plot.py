"""读取实时实拍归档，图中只展示硬件计时。"""

import csv
import tarfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

base = Path("results/cam2")
for folder in [Path("build"), Path.home() / ".local/share/fonts"]:
    font = folder / "NotoSansCJKsc-Regular.otf"
    if font.exists():
        font_manager.fontManager.addfont(font)
        break
plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK SC",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.titlelocation": "left",
        "font.size": 10,
    }
)
with (base / "video.csv").open() as f:
    v = {row["test"]: row for row in csv.DictReader(f)}
with tarfile.open(base / "raw.tar.xz") as tar:
    a = np.genfromtxt(
        [
            s
            for s in tar.extractfile("full.frames").read().decode().splitlines()
            if not s.startswith("#")
        ],
        names=True,
        delimiter=",",
    )[12:]
    heat = np.genfromtxt(tar.extractfile("full.csv"), delimiter=",", names=True)
    rt = np.loadtxt(tar.extractfile("full.rt"), delimiter=",", skiprows=2)
blue, red, green = "#40568a", "#b3532d", "#116d63"
fig, ax = plt.subplots(2, 2, figsize=(12.6, 7.6), layout="constrained")
fig.suptitle("DuckBuddy   /   CAM2 实拍与联合负载", fontsize=17)
p = ax[0, 0]
tags = ["auto", "serial", "pipe1080", "full"]
for i, k in enumerate(tags):
    val = float(v[k]["fps"])
    p.barh(i, val, color=red if i < 2 else green)
    p.text(val + 0.3, i, f"{val:.2f}", va="center")
p.set(
    yticks=range(len(tags)),
    yticklabels=["默认曝光采集", "逐帧等待", "跨帧重叠", "联合负载"],
    xlim=(0, 35),
    xlabel="有效吞吐 (FPS)",
    title="01   1080p · 按驱动时间戳计",
)
p.invert_yaxis()
p = ax[0, 1]
t = (a["driver_us"] - a["driver_us"][0]) * 1e-6
for key, name, col in [
    ("encoded_us", "编码完成", blue),
    ("vip_done_us", "推理完成", green),
]:
    p.plot(t, (a[key] - a["driver_us"]) * 0.001, color=col, lw=0.65, label=name)
p.axhline(1000 / 30, color=red, ls=":", label="30 FPS 的帧间隔")
p.set(
    xlabel="时间 (s)",
    ylabel="延迟 (ms)",
    title="02   从驱动时间戳到各阶段完成",
    ylim=(0, None),
)
p.legend(ncol=3, loc="lower center", fontsize=9)
p = ax[1, 0]
for x, name, col in zip(rt.T[:2], ["唤醒", "计算完成"], [green, blue]):
    p.loglog(
        np.sort(x / 1000),
        np.arange(len(x), 0, -1) * 100 / len(x),
        color=col,
        label=name,
    )
p.set(
    xlabel="偏离计划时刻 (µs)",
    ylabel="达到该值的比例 (%)",
    title="03   CPU7 · 1 kHz 虚拟线程 · 120,000 拍",
)
p.set_xticks([2, 3, 5, 10, 20, 50], ["2", "3", "5", "10", "20", "50"])
p.xaxis.set_minor_formatter(plt.NullFormatter())
p.legend()
p = ax[1, 1]
for k, name, col in [
    ("cpub", "A76", red),
    ("cpul", "A55", blue),
    ("npu", "NPU", green),
    ("ddr", "DDR", "#876d21"),
]:
    p.plot(
        heat["elapsed"],
        heat[k + "_thermal_zone"] * 0.001,
        label=name,
        color=col,
        lw=0.85,
    )
p.set(xlabel="时间 (s)", ylabel="温度 (°C)", title="04   综合测试 · 包含启动和停止阶段")
p.legend(ncol=4, fontsize=9)
for p in ax.flat:
    p.grid(axis="x", alpha=0.12)
fig.savefig(base / "camera.png", dpi=140)
