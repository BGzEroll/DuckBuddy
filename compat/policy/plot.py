#!/usr/bin/env python3
"""Plot the measured runs offline, in the same directories as preflight.py."""

import argparse
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from preflight import rows

cli = argparse.ArgumentParser(description=__doc__)
cli.add_argument("sync", type=Path)
cli.add_argument("walk", type=Path)
cli.add_argument("output", type=Path)
args = cli.parse_args()
for font in matplotlib.font_manager.findSystemFonts():
    if "NotoSansCJKsc" in font:
        matplotlib.font_manager.fontManager.addfont(font)
plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK SC",
        "axes.unicode_minus": False,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "font.size": 10,
    }
)
ink = "#192f46"
blue = "#1367ac"
green = "#038275"
red = "#c04329"
fig, axes = plt.subplots(2, 2, figsize=(12, 7.5), layout="constrained")
fig.suptitle(
    "DuckBuddy  /  r16 只读影子运行     ·     真实静态反馈，候选关节标定",
    color=ink,
    fontsize=17,
)
a, b, c, d = axes.flat
joints = json.loads((args.sync / "preflight.json").read_text())["joints"]
q = [j["off_deg"] for j in joints]
a.bar(range(15), q, color=[red if abs(x) > 100 else blue for x in q], width=0.65)
a.set_xticks(range(15), [j["id"] for j in joints])
for y in [-100, 100]:
    a.axhline(y, color=red, linestyle="--", linewidth=1)
a.set(xlabel="舵机 ID（原作者顺序）", ylabel="相对 Home（°）", ylim=(-205, 205))
a.set_title(f"01   候选零点下，{sum(abs(x) > 100 for x in q)} 个关节超过启动阈值")
for path, label, color in [
    (args.sync, "同步", blue),
    (args.walk, "异步有效段", green),
]:
    raw = list(rows(path / "samples.jsonl"))
    start = raw[0]["start_ns"]
    b.plot(
        [(s["start_ns"] - start) / 1e9 for s in raw],
        [(s["finish_ns"] - s["start_ns"]) / 1e6 for s in raw],
        color=color,
        lw=1.5,
        label=label,
    )
b.axhline(10, ls="--", color=red, lw=1, label="100 Hz 周期")
b.set(xlabel="各自起始后的时间（s）", ylabel="只读事务（ms）", ylim=(6.5, 10.5))
b.legend(frameon=False, ncols=3, loc="lower right", fontsize=9)
b.set_title(f"02   异步有效反馈 {len(raw)} 组")
trace = list(rows(args.walk / "trace.jsonl"))
i = max(
    range(15), key=lambda j: max(abs(r["filtered"][j] - r["virtual"][j]) for r in trace)
)
for key, label, color in [
    ("unfiltered", "散射后", blue),
    ("filtered", "低通后", green),
    ("virtual", "安全限幅后", red),
]:
    c.plot([math.degrees(r[key][i]) for r in trace], label=label, lw=1.7, color=color)
c.set(xlabel="行走策略帧", ylabel="虚拟目标（°）")
c.set_title(f"03   ID {joints[i]['id']}    {joints[i]['joint']}    ·    无实际写入")
c.legend(frameon=False, ncols=3, fontsize=9)
t = list(rows(args.sync / "trace.jsonl"))
d.plot([math.degrees(math.acos(-r["gravity"][2])) for r in t], color=green, lw=1.4)
d.set(xlabel="站立策略帧", ylabel="与竖直方向的夹角（°）", ylim=(16.8, 17.7))
d.set_title("04   融合重力投影，绝对姿态待外部基准复核")
for ax in axes.flat:
    ax.set_axisbelow(True)
    ax.grid(axis="y", alpha=0.22)
    ax.title.set_color(ink)
fig.savefig(args.output, dpi=145)
