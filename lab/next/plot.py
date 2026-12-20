"""长测时序和独立工况比较图，在 lab 下调用。"""

import csv
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

for f in (
    Path("build/NotoSansCJKsc-Regular.otf"),
    Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf",
):
    if f.exists():
        font_manager.fontManager.addfont(f)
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
blue, green, red, purple = "#375197", "#067067", "#c15a30", "#822c63"

out = Path("results/deep")


def timeline(plots):
    fig, ax = plt.subplots(2, 2, figsize=(13, 7.8), layout="constrained")
    fig.suptitle("DuckBuddy  /  A733 长时联合负载", fontsize=17)
    p = ax[0, 0]
    p.plot(plots["t"] / 60, plots["temp"], lw=0.8, color=red, label="最高温区")
    p.axhline(82, ls=":", color="black")
    p.set(title="01  最高温区与实测 CPU 频率", xlabel="分钟", ylabel="°C")
    q = p.twinx()
    q.step(plots["t"] / 60, plots["big"], label="A76", color=blue)
    q.step(plots["t"] / 60, plots["little"], label="A55", color=green)
    q.set(ylabel="MHz", ylim=(800, 2600))
    q.legend(loc="upper left", ncol=2, framealpha=0.8)
    p.set_ylim(50, 90)
    p = ax[0, 1]
    x = plots["rt"].reshape(-1, 1000)
    for z, c, label in [
        (x.max(axis=1), red, "每秒最慢"),
        (np.percentile(x, 99, axis=1), blue, "每秒 P99"),
    ]:
        p.plot(np.arange(len(z)) / 60, z, lw=0.8, label=label, color=c)
    p.axhline(1000, ls=":", color="black")
    p.set(title="02  1 kHz 离线策略完成时间", xlabel="分钟", ylabel="µs")
    p.legend()
    p = ax[1, 0]
    p.plot(plots["ft"] / 60, plots["cam"], color=green, lw=0.6)
    p.set(
        title="03  1080p 驱动时间戳至编码与推理后处理完成", xlabel="分钟", ylabel="ms"
    )
    p = ax[1, 1]
    p.plot(plots["ut"][1:] / 60, plots["uart"][1:] / 1000, color=purple, lw=0.5)
    p.set(title="04  100 Hz 只读 UART7 往返", xlabel="分钟", ylabel="ms")
    for p in ax.flat:
        p.grid(alpha=0.15)
    fig.savefig(out / "timeline.png", dpi=145)


def table(name):
    with (out / (name + ".csv")).open() as f:
        return list(csv.DictReader(f))


def comparison():
    data = table("compute")
    cases = ["cpu5", "cpu6", "cl-repeat", "es6", "vk6"]
    colors = ["#697580", blue, green, red, purple]
    tests = [
        ("f4", "256 次 FP32 FMA"),
        ("mul", "128 次 UINT32 乘加"),
        ("sobel", "Sobel 梯度"),
        ("denoise", "9×9 保边滤波"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.2), layout="constrained")
    fig.suptitle("A733   /   512 × 512 单次任务耗时  ·  中位数", fontsize=17)
    for ax, (op, title) in zip(axes.flat, tests):
        full = []
        compute = []
        for case in cases:
            (r,) = [
                r
                for r in data
                if r["case"] == "bench-" + case + ".result"
                and r["op"] == op
                and r["width"] == "512"
                and r["batch"] == "1"
                and r["wg"] == "128"
            ]
            assert r["passed"] == "1"
            full.append(float(r["end_to_end_per_op_us"]) / 1000)
            compute.append(float(r["resident_us_median"]) / 1000)
        ax.set_title(title, pad=10)
        ax.set_yticks(
            range(5), ["A55 NEON", "A76 NEON", "OpenCL", "OpenGL ES", "Vulkan"]
        )
        ax.invert_yaxis()
        ax.grid(axis="x", alpha=0.15)
        ax.set_xlim(0, max(full) * 1.23)
        ax.barh(range(5), full, color=colors, height=0.55, alpha=0.23)
        ax.barh(range(5), compute, color=colors, height=0.55)
        for i, d in enumerate(full):
            ax.text(d + max(full) * 0.016, i, f"{d:.2f}", ha="left", va="center")
        ax.set_xlabel("毫秒")
    fig.supxlabel(
        "深色为提交到完成，浅色延伸至含上传和读回的总耗时。CPU 使用原生内存。各后端校验相同输入。",
        fontsize=10,
    )
    fig.savefig(out / "compute.png", dpi=145)
    plt.close(fig)


def serial():
    data = {r["test"]: r for r in table("serial")}
    keys = ["irq4base", "once100", "cyc100", "once500", "cyc500", "vk6", "vk5"]
    labels = [
        "IRQ 在 CPU4 · 动态 100 Hz",
        "单次 DMA · 动态 100 Hz",
        "循环 DMA · 动态 100 Hz",
        "单次 DMA · 固定 500 Hz",
        "循环 DMA · 固定 500 Hz",
        "视觉共用 CPU6 · 100 Hz",
        "视觉独立 CPU5 · 100 Hz",
    ]
    if "steady" in data:
        keys.append("steady")
        labels.append("31 分钟全负载 · 100 Hz")
    fig, ax = plt.subplots(figsize=(10.8, 4.9), layout="constrained")
    y = np.arange(len(keys))
    ax.set_yticks(y, labels)
    ax.set_title("UART7   /   只读 IMU 成功包往返时间", fontsize=15, pad=16)
    seq = [
        [float(data[k]["rtt_us_" + field]) / 1e3 for k in keys]
        for field in ("median", "p99", "max")
    ]
    ax.hlines(y, seq[0], seq[2], color="#c6cdd6", lw=2)
    for x, c, m, t in zip(
        seq, [blue, green, red], ["o", "D", "|"], ["中位数", "P99", "最慢"]
    ):
        ax.scatter(x, y, s=55, marker=m, color=c, label=t, zorder=3)
    for i, v in enumerate(seq[2]):
        ax.annotate(
            f"{v:.3f}", (v, i), xytext=(7, 0), textcoords="offset points", va="center"
        )
    ax.set_xlim(1.5, max(seq[2]) * 1.08)
    ax.set_ylim(len(keys) - 0.5, -1.25)
    ax.legend(loc="upper right", ncol=3, frameon=False)
    ax.grid(axis="x", alpha=0.2)
    ax.set_xlabel("毫秒    /    首笔 INFO 除外，失败与超时见 serial.csv")
    fig.savefig(out / "serial.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    comparison()
    serial()
