"""离线统计，直接读取仓库内的压缩记录，或指定另一批板上 data 目录。"""

import csv
import re
import sys
import tarfile
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

out = Path(sys.argv[2] if len(sys.argv) > 2 else "results")
out.mkdir(exist_ok=True)
if len(sys.argv) > 1:
    root = Path(sys.argv[1])
    data = {
        str(p.relative_to(root)): p.read_text() for p in root.rglob("*") if p.is_file()
    }
else:
    with tarfile.open("results/raw.tar.xz") as tar:
        data = {p.name: tar.extractfile(p).read().decode() for p in tar if p.isfile()}


def table(name, rows):
    if not rows:
        return
    with (out / (name + ".csv")).open("w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        for row in rows:
            w.writerow(
                {
                    k: (
                        round(float(v), 7) if isinstance(v, (float, np.floating)) else v
                    )
                    for k, v in row.items()
                }
            )


def values(text):
    return np.loadtxt(
        [x for x in text.splitlines() if re.match(r"^\d+,", x)], delimiter=",", ndmin=2
    )


def pct(a):
    return dict(
        zip(
            ["mean", "p50", "p95", "p99", "p999", "max"],
            [np.mean(a), *np.percentile(a, [50, 95, 99, 99.9]), np.max(a)],
        )
    )


def rate(t):
    return 1e9 / np.diff(t).mean()


rt = []
nets = []
tof = []
imu = []
video = []
udp = []
ipc = []
thermal = []
compute = []
lat = {}
heat = {}
for file, txt in sorted(data.items()):
    name = file.rsplit(".", 1)[0]
    if not txt:
        continue
    if name.startswith("rt-"):
        tag, core, hz, policy, lock = re.fullmatch(
            r"rt-(\w+)-([\d-]+)-(\d+)-(\d)-(\d)", name
        ).groups()
        step = 1e6 / int(hz)
        a = values(txt)
        wake, finish = a[:, :2].T / 1e3
        lat[name] = wake
        rt.append(
            dict(
                tag=tag,
                core=core,
                hz=int(hz),
                policy=policy,
                lock=lock,
                n=len(wake),
                **pct(wake),
                jitter_std_us=np.diff(wake).std(),
                jitter_abs_max_us=abs(np.diff(wake)).max(),
                finish_p99_us=np.percentile(finish, 99),
                finish_p999_us=np.percentile(finish, 99.9),
                finish_max_us=max(finish),
                late_wake=sum(wake >= step),
                miss=sum(finish >= step),
                migrations=sum(np.diff(a[:, 2]) != 0),
                **dict(
                    re.findall(
                        r"(minor|major|voluntary|involuntary)=(\d+)",
                        txt.splitlines()[0],
                    )
                ),
            )
        )
    elif "run_ns," in txt and "# wall_ns=" in txt:
        a = values(txt)
        vip = "hw_us" in txt
        run = a[:, int(vip)] / 1000
        end, cpu, rss = map(
            int, re.search(r"# wall_ns=(\d+) cpu_ns=(\d+) rss_KiB=(\d+)", txt).groups()
        )
        compare = "yolo" not in name and "two" not in name
        nets.append(
            dict(
                model=name,
                n=len(run),
                **pct(run),
                in_us=a[:, 0].mean() / 1000 if vip else 0,
                out_us=a[:, 2].mean() / 1000 if vip else 0,
                hw_us=a[:, 3].mean() if vip else "",
                cpu_pct=100 * cpu / end,
                rss_kib=rss,
                wall_fps=len(a) * 1e9 / end,
                mae=a[:, 5 if vip else 1].mean() if compare else "",
                maxerr=a[:, 6 if vip else 2].max() if compare else "",
                over_10ms=sum(run > 10000),
            )
        )
    elif "ready_ns,read_ns" in txt:
        a = values(txt)
        ts = a[:, 0]
        status = a[:, 4::2]
        stride = 4 if status.shape[1] == 64 else 1
        tof.append(
            {
                "test": name,
                "n": len(ts),
                "hz": rate(ts),
                "p99_dt_ms": np.percentile(np.diff(ts), 99) / 1e6,
                "max_dt_ms": np.max(np.diff(ts)) / 1e6,
                "read_us": a[:, 1].mean() / 1e3,
                "status5_pct": (status == 5).mean() * 100,
                "seq_gaps": sum(np.diff(a[:, 2]) % 128 != stride),
            }
        )
    elif "axes_ticks" in txt:
        a = values(txt)
        t = a[:, 0]
        d = a[-1] - a[0]
        valid = a[:, 2][a[:, 2] > 0]
        imu.append(
            dict(
                test=name,
                n=len(t),
                hz=rate(t),
                **pct(a[:, 1] / 1000),
                busy_samples=len(valid),
                busy_median_us=np.median(valid) / 1000 if len(valid) else "",
                overruns=int(d[4]),
                line=int(d[5]),
                axes_hz=d[8] * 1e6 / d[10],
                fusion_hz=d[11] * 1e6 / d[13],
                axes_age_p99_us=np.percentile(a[:, 6] - a[:, 10], 99),
                fusion_age_p99_us=np.percentile(a[:, 6] - a[:, 13], 99),
                accel_norm=np.linalg.norm(a[:, 14:17], axis=1).mean(),
            )
        )
    elif "# frames " in txt:
        frames, wall, cpu, rss = map(
            int,
            re.search(
                r"# frames (\d+) wall_ns (\d+) cpu_ns (\d+) rss_kib (\d+)", txt
            ).groups(),
        )
        total = int(re.search(r"num-buffers=(\d+)", txt)[1])
        a = values(txt)
        assert frames == len(a)
        video.append(
            {
                "test": name,
                "expected": total,
                "frames": frames,
                "lost": total - frames,
                "fps": rate(a[:, 0]),
                "wall_fps": frames * 1e9 / wall,
                "cpu_pct": 100 * cpu / wall,
                "rss_kib": rss,
                "p99_gap_ms": np.percentile(np.diff(a[:, 0]), 99) / 1e6,
                "bytes": a[:, 1].sum(),
            }
        )
    elif txt.startswith("seq,ns,bytes"):
        a = values(txt)
        for size in [64, 1400]:
            t = a[a[:, 2] == size, 1]
            udp.append(
                dict(
                    test=name,
                    size=size,
                    n=len(t),
                    timeouts=sum(t < 0),
                    **pct(t[t >= 0] / 1e6),
                )
            )
    elif "bytes,rtt_ns" in txt:
        a = values(txt)
        for b in np.unique(a[:, 0]):
            t = a[a[:, 0] == b, 1] / 1000
            ipc.append(
                dict(
                    test=name,
                    bytes=int(b),
                    n=len(t),
                    **pct(t),
                    both_MBps=2 * b / t.mean(),
                )
            )
    elif txt.startswith("elapsed,cpub"):
        a = np.loadtxt(txt.splitlines()[1:], delimiter=",", ndmin=2)
        if len(a) < 2:
            continue
        heat[name] = a
        thermal.append(
            {
                "test": name,
                "seconds": a[-1, 0],
                "peak_C": a[:, 1:6].max() / 1e3,
                "big_MHz": a[:, 7].mean() / 1000,
                "little_MHz": a[:, 6].mean() / 1000,
                "gpu_MHz": a[:, 8].mean() / 1e6,
                "npu_MHz": a[:, 9].mean() / 1e6,
                "system_busy_pct": 100
                * (a[-1, -2] - a[0, -2])
                / (a[-1, -1] - a[0, -1]),
            }
        )
    elif "scale_ns,infer_ns,sum" in txt or "kernel_ns,read_ns" in txt:
        a = values(txt)
        compute.append(
            dict(
                test=name,
                n=len(a),
                **pct(a[:, 1] / 1000),
                input_us=a[:, 0].mean() / 1000,
                kernel_GFLOPS=a[:, 3].mean() if a.shape[1] == 5 else "",
                read_us=a[:, 2].mean() / 1000 if a.shape[1] == 5 else "",
            )
        )
for key, rows in {
    "rt": rt,
    "nets": nets,
    "tof": tof,
    "imu": imu,
    "video": video,
    "udp": udp,
    "ipc": ipc,
    "thermal": thermal,
    "compute": compute,
}.items():
    table(key, rows)
if "bandwidth.csv" in data:
    raw = list(csv.DictReader(data["bandwidth.csv"].splitlines()))
    summary = []
    for name in dict.fromkeys(r["scenario"] for r in raw):
        selected = [
            r for r in raw if r["scenario"] == name and float(r["elapsed"]) >= 1
        ]
        summary.append(
            dict(
                scenario=name,
                n=len(selected),
                **{
                    k: np.median([int(r[k]) for r in selected]) * 0.01024
                    for k in list(raw[0])[2:]
                },
            )
        )
    table("bandwidth", summary)
# A733 本次整套数据的可视化。部分复测仅输出 CSV。
if (
    not {"sustain", "cpu", "capped", "io", "idle", "mixfull"} <= heat.keys()
    or not ipc
    or not any(r["model"] == "ort-stand-7" for r in nets)
):
    sys.exit()
plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK SC",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.titlelocation": "left",
        "axes.titleweight": "normal",
        "font.size": 10,
    }
)
for folder in [Path("build"), Path.home() / ".local/share/fonts"]:
    font = folder / "NotoSansCJKsc-Regular.otf"
    if font.exists():
        font_manager.fontManager.addfont(font)
        break
fig, ax = plt.subplots(2, 2, figsize=(13, 8), layout="constrained")
fig.suptitle("DuckBuddy   /   A733 实机测量", fontsize=18, fontweight="normal")
colors = ["#006762", "#df7030", "#495598", "#962f4e", "#667376"]
p = ax[0, 0]
for (tag, title), color in zip(
    [
        ("idle", "默认空载"),
        ("io", "未绑核读盘"),
        ("mixfull", "全负载 30 秒"),
        ("sustain", "全负载 120 秒"),
    ],
    colors,
):
    x = np.sort(lat["rt-" + tag + "-7-1000-1-1"])
    p.loglog(x, np.arange(len(x), 0, -1) / len(x) * 100, label=title, color=color)
p.axvline(1000, ls=":", color="black")
p.set(
    xlabel="唤醒延迟 (µs)",
    ylabel="达到该延迟的比例 (%)",
    title="01   CPU7 · FIFO 60 · 1 kHz 尾部延迟",
)
p.legend()
p = ax[0, 1]
for (tag, title), color in zip(
    [
        ("cpu", "八核满载，触发停止"),
        ("capped", "八核限频 1.404 GHz"),
        ("sustain", "综合负载"),
    ],
    colors,
):
    a = heat[tag]
    p.plot(a[:, 0], a[:, 1:6].max(axis=1) / 1000, label=title, color=color)
p.axhline(82, ls=":", color="black")
p.set(xlabel="时间 (s)", ylabel="温度 (°C)", title="02   五个温区的瞬时最高值")
p.legend()
p = ax[1, 0]
models = [
    "ort-stand-4",
    "ort-stand-7",
    "ort-stand-6,7",
    "vip-stand-fp16-0",
    "vip-stand-int16-0",
    "vip-stand-uint8-0",
]
for j, m in enumerate(models):
    r = next(x for x in nets if x["model"] == m)
    p.barh(j, r["mean"], color=colors[0 if j < 3 else 2])
    p.text(r["mean"] + 3, j, f"{r['mean']:.1f}", va="center")
p.set(
    yticks=range(6),
    yticklabels=["A55", "A76", "2 × A76", "NPU FP16", "NPU INT16", "NPU UINT8"],
    title="03   站立策略 · 单次同步调用均值",
    xlabel="耗时 (µs)",
    xlim=(0, 285),
)
p.invert_yaxis()
p = ax[1, 1]
for b in np.unique([x["bytes"] for x in ipc])[:5]:
    r = next(x for x in ipc if x["bytes"] == b)
    p.scatter(r["bytes"], r["p50"], color=colors[0])
for field, label, color in [("p50", "中位数", colors[0]), ("p99", "P99", colors[1])]:
    p.plot(
        [x["bytes"] for x in ipc[:5]],
        [x[field] for x in ipc[:5]],
        "o-",
        label=label,
        color=color,
    )
p.set(
    xlabel="单程载荷 (B)", ylabel="往返 (µs)", title="04   E902 · 邮箱与共享 SRAM 往返"
)
p.legend()
for p in ax.flat:
    p.grid(axis="y", alpha=0.18)
fig.savefig(out / "overview.png", dpi=155)
