"""复算阶段二原始观测值，按负载和调频段分别统计。"""

import csv
import io
import json
import re
import sys
import tarfile
from pathlib import Path

import numpy as np

out = Path("results/deep")
out.mkdir(exist_ok=True, parents=True)
if len(sys.argv) > 1:
    root = Path(sys.argv[1])
    names = {str(p.relative_to(root)) for p in root.rglob("*") if p.is_file()}

    def get(k):
        return (root / k).read_text()
else:
    with tarfile.open(out / "raw.tar.xz") as tar:
        raw = {p.name: tar.extractfile(p).read() for p in tar if p.isfile()}
    names = set(raw)

    def get(k):
        return raw[k].decode()


def save(name, rows):
    if not rows:
        return
    with (out / (name + ".csv")).open("w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        for r in rows:
            w.writerow(
                {
                    k: round(float(v), 6) if isinstance(v, (float, np.floating)) else v
                    for k, v in r.items()
                }
            )


def stats(prefix, x):
    avg, q50, q95, q99, q999, peak = (
        np.mean(x),
        *np.percentile(x, [50, 95, 99, 99.9]),
        np.max(x),
    )
    return {
        prefix + k: v
        for k, v in zip(
            ("_avg", "_median", "_p95", "_p99", "_p999", "_max"),
            (avg, q50, q95, q99, q999, peak),
        )
    }


def fields(k):
    text = get(k)
    header = next(x for x in text.splitlines() if not x.startswith("#"))
    a = np.loadtxt(
        io.StringIO(text[text.index(header) + len(header) :]), delimiter=",", ndmin=2
    )
    return dict(zip(header.split(","), a.T))


def uart(name, k):
    txt = get(k)
    head = txt.partition("\n")[0].split(",")
    count = len(head)
    use = [
        "seq",
        "issue_ns",
        "rtt_ns",
        "reads",
        "received",
        "issued",
        "first",
        "last",
        "gap",
        "tick_gap",
        "irq",
        "high",
        "hw",
        "sw",
        "fe",
        "pe",
        "brk",
        "b0",
        "b1",
        "bfrom",
        "bto",
        "bcpu",
    ]
    a = np.loadtxt(
        io.StringIO(txt),
        skiprows=1,
        delimiter=",",
        ndmin=2,
        usecols=[head.index(col) for col in use],
    )
    u = dict(zip(use, a.T))
    failures = [
        s.split(",")
        for s in txt.splitlines()[1:]
        if s and s[0].isdigit() and not s.endswith(",ok")
    ]
    valid = len(a) - len(failures)
    assert all(len(f) == count for f in failures)
    assert np.all(np.diff(u["seq"]) % 65536 == 1)
    assert valid <= 1 or np.all(u["received"][1:valid] == 134)
    ok = slice(1, valid)
    bad = failures[0][-1] if failures else ""
    rtts = u["rtt_ns"][ok] / 1000
    cost = re.search(r"wall_ns=(\d+) cpu_ns=(\d+)", txt)
    fault = dict(zip(head, failures[0])) if failures else {}
    delta = lambda x, y: (
        (int(fault[x]) - int(fault[y])) / 1000 if fault.get(x, "0") != "0" else ""
    )
    row = {
        "test": name,
        "accepted": valid,
        "failure": bad,
        "failed_bytes": fault.get("received", ""),
        "hw": sum(u["hw"]),
        "sw": sum(u["sw"]),
        "framing": sum(u["fe"]),
        "parity": sum(u["pe"]),
        "breaks": sum(u["brk"]),
        "crc_errors": int(bad == "crc"),
        "timeout": len(failures) if u["rtt_ns"][-1] >= 59000000 else 0,
        "fifo_or_dma_max": np.max(u["high"]),
        "probe_gap_max_us": max(u["tick_gap"]) / 1e3,
        "fault_from_issue_us": delta("fault", "issued"),
        "dvfs_begin_us": delta("b0", "issued"),
        "dvfs_end_us": delta("b1", "issued"),
        "from_khz": fault.get("bfrom", ""),
        "to_khz": fault.get("bto", ""),
        "cpu": fault.get("bcpu", ""),
        "cpu_pct": 100 * int(cost[2]) / int(cost[1]) if cost else "",
        "reads": np.mean(u["reads"][ok]) if valid > 1 else "",
        "irq_per_reply": np.mean(u["irq"][ok]) if valid > 1 else "",
        **stats("rtt_us", rtts if valid > 1 else [np.nan]),
    }
    return row, u


serial = []
runs = []
phases = []
plots = {}
for k in sorted(names):
    if k.endswith(".uart") or k == "irq-q.csv":
        serial.append(uart(k.split(".")[0], k)[0])


def integrated(filename):
    global plots
    tag = filename.split("/")[0]
    meta = json.loads(get(filename))
    row, u = uart(tag, tag + "/uart")
    serial.append(row)
    cam = fields(tag + "/frames")
    t = fields(tag + "/tof")
    udp = fields(tag + "/net")
    sd = fields(tag + "/sd")
    pmu = fields(tag + "/nsi")
    thermal = fields(tag + "/temp.csv")
    period = fields(tag + "/period")
    seconds = meta["seconds"]
    irq = meta["irq"]
    frames = len(cam["seq"])
    assert not any(meta["rc"].values())
    assert irq["vipcore_0"] == irq["5440000.g2d"] == irq["cedar_dev_ve2"] == frames
    assert (irq["pvrsrvkm"] > 0) == ("vk" in meta["mode"])
    assert row["accepted"] == (seconds + 6) * 100 + 1 and not row["failure"]
    assert len(period["wake_ns"]) == seconds * 1000 and min(cam["cycles"]) > 0
    assert len(t["ready_ns"]) == (seconds + 10) * 15
    assert "# decode_error=0" in get(tag + "/frames")
    errors = [
        int(n) for n in re.findall(r"planar_max_error=(\d+)", get(tag + "/frames"))
    ]
    assert max(errors) <= 1 and len(errors) == frames // 300 + 1
    assert np.all(cam["avc_bytes"] > 0) and np.ptp(cam["score_mean"][12:]) > 0
    log = get(tag + "/run.log")
    start = cam["driver_us"][0]
    finish = period["finish_ns"] / 1e3
    wakes = period["wake_ns"] / 1e3
    temp = (
        np.max(
            [x for name, x in thermal.items() if name.endswith("_thermal_zone")], axis=0
        )
        / 1000
    )

    def view(label, sel, fr, ts, us):
        period_end = finish[sel]
        delay = (cam["finish_us"] - cam["driver_us"])[fr] / 1000
        frame_t = cam["driver_us"][fr]
        seq = cam["seq"][fr]
        return {
            "test": tag,
            "phase": label,
            "n": len(period_end),
            "miss": sum(period_end >= 1000),
            **stats("wake_us", wakes[sel]),
            **stats("end_us", period_end),
            "jitter_us": np.std(np.diff(wakes[sel])),
            "fps": 1e6 / np.diff(frame_t).mean(),
            "gaps": int(seq[-1] - seq[0] + 1 - len(seq)),
            **stats("video_ms", delay),
            "post_us": cam["post_us"][fr].mean(),
            "rgb_us": cam["rgb_us"][fr].mean(),
            "uart_p99_us": np.percentile(u["rtt_ns"][us], 99) / 1000,
            "peak_c": max(temp[ts]),
        }

    agg = view("all", slice(None), slice(None), slice(None), slice(1, None))
    ct = get(tag + "/frames")
    wall, cpu = map(int, re.search(r"wall_ns=(\d+) cpu_ns=(\d+)", ct).groups())
    runs.append(
        {
            **agg,
            "camera_cpu_pct": cpu * 100 / wall,
            "frames": frames,
            "nms_in": sum(cam["proposed"]),
            "nms_out": sum(cam["kept"]),
            "npu_us": np.mean(cam["hw_us"]),
            "enc_us": np.mean(cam["enc_us"]),
            "xrun": len(re.findall(r"(?:underrun|overrun)!!!", log)),
            "tof_hz": 1e9 / np.diff(t["ready_ns"]).mean(),
            "tof_seq_gaps": sum(np.diff(t["seq"]) % 128 != 4),
            "net_sent": (seconds + 7) * 100,
            "net_unique": len(np.unique(udp["seq"])),
            "net_p99_ms": np.percentile(udp["rtt_ns"], 99) / 1e6,
            "net_max_ms": max(udp["rtt_ns"]) / 1e6,
            "read_p99_us": np.percentile(sd["read_us"], 99),
            "read_max_us": max(sd["read_us"]),
            "sync_max_us": max(sd["write_sync_us"]),
            **{
                k + "_MBps": np.median(pmu[k]) * 0.01024
                for k in ("total", "npu", "gpu", "ve2", "g2d", "csi", "isp")
            },
            "peak_c": max(temp),
        }
    )
    if seconds >= 1800:
        # 时序数组按 ORT 预热线程的启动偏移对齐。分段两侧去掉 2 秒，整组保留切换峰值。
        offset = float(
            re.search(r"([0-9.]+) taskset -c 7 build/ort .* 1000$", log, re.MULTILINE)[
                1
            ]
        )
        transitions = []
        for key in ["thermal-step.txt", "third-step.txt"]:
            if tag + "/" + key in names:
                for l in get(tag + "/" + key).splitlines():
                    a, b, c, d = l.split()
                    if b != "restore":
                        transitions.append((int(a) / 1000, int(c), int(d)))
        pt = np.arange(len(finish)) / 1000
        ft = (cam["driver_us"] - start) / 1e6
        ut = (u["issue_ns"] / 1e3 - start) / 1e6
        times = thermal["elapsed"]
        limits = [(-1, 1794000, 2002000)] + sorted(transitions)
        for i, (ts, l, b) in enumerate(limits):
            when = (ts - start) / 1e6 if i else 0
            until = (limits[i + 1][0] - start) / 1e6 if i + 1 < len(limits) else ft[-1]
            inside = lambda x, begin=when + 2, end=until - 2: (x > begin) & (x < end)
            if until - when < 5:
                continue
            phases.append(
                view(
                    f"{l / 1000:g}/{b / 1000:g}",
                    inside(pt + offset - 3),
                    inside(ft),
                    inside(times - 3),
                    inside(ut),
                )
            )
        plots = {
            "rt": finish,
            "temp": temp,
            "t": times,
            "ft": ft,
            "cam": (cam["finish_us"] - cam["driver_us"]) / 1000,
            "late": wakes,
            "ut": ut,
            "uart": u["rtt_ns"] / 1e3,
            "big": thermal["policy6"] / 1000,
            "little": thermal["policy0"] / 1000,
        }


for filename in sorted(names):
    if filename.endswith("/done.json"):
        integrated(filename)
save("serial", serial)
save("rig", runs)
save("frequencies", phases)
print("verified", len(serial), "serial runs,", len(runs), "integrated runs")

bench = []
for file in sorted(names):
    if not re.search(r"(bench-|parallel-).*\.result$", file):
        continue
    lines = [s for s in get(file).splitlines() if s and s[0] != "#"]
    if not lines:
        continue
    groups = {}
    for row in csv.DictReader(lines):
        key = tuple(row[k] for k in ["api", "core", "op", "width", "wg", "batch"])
        groups.setdefault(key, []).append(row)
    for (api, core, op, width, wg, batch), rows in groups.items():
        size = int(width) ** 2

        def timing(col, rows=rows):
            return np.array([int(r[col]) for r in rows]) / 1000

        compute = timing("submit_wait_ns") / int(batch)
        upload = timing("upload_ns")
        download = timing("read_ns")
        valid = max(float(r["maxerr"]) for r in rows)
        rate = (
            size * 512 * (2 if op == "f16" else 1) / np.median(compute) / 1000
            if op.startswith("f")
            else ""
        )
        bench.append(
            {
                "case": file,
                "api": api,
                "core": core,
                "op": op,
                "width": width,
                "wg": wg,
                "batch": batch,
                "samples": len(rows),
                "error": valid,
                "GFLOPS": rate,
                "upload_us": np.median(upload),
                "download_us": np.median(download),
                "end_to_end_per_op_us": np.median(
                    compute + (upload + download) / int(batch)
                ),
                **stats("resident_us", compute),
            }
        )
save("compute", bench)
nets = []
for file in sorted(names):
    if not file.endswith((".model", ".small", ".large")):
        continue
    text = get(file)
    data = np.loadtxt(
        [x for x in text.splitlines() if re.match("^[0-9]+,", x)],
        delimiter=",",
        ndmin=2,
    )
    vip = "cycles" in text
    dur, cpu, rss = map(
        int, re.search(r"# wall_ns=(\d+) cpu_ns=(\d+) rss_KiB=(\d+)", text).groups()
    )
    if vip:
        assert np.min(data[:, 4]) > 0
    run = data[:, int(vip)] / 1e3
    nets.append(
        {
            "test": file,
            "n": len(data),
            "cpu_pct": cpu * 100 / dur,
            "rss_kib": rss,
            "MAE": data[:, 5 if vip else 1].mean()
            if not file.endswith(".large")
            else "",
            "max_error": data[:, 6 if vip else 2].max()
            if not file.endswith(".large")
            else "",
            "input_us": data[:, 0].mean() / 1000 if vip else "",
            "output_us": data[:, 2].mean() / 1000 if vip else "",
            "hardware_us": data[:, 3].mean() if vip else "",
            "fps": len(data) * 1e9 / dur,
            **stats("run_us", run),
        }
    )
save("edges", nets)
if plots:
    import matplotlib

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
    fig, ax = plt.subplots(2, 2, figsize=(13, 7.8), layout="constrained")
    fig.suptitle("DuckBuddy  /  A733 长时联合负载", fontsize=17)
    p = ax[0, 0]
    p.plot(plots["t"] / 60, plots["temp"], lw=0.8, color=red, label="最高温区")
    p.axhline(82, ls=":", color="black")
    p.set(title="01  温度和调频阶段", xlabel="分钟", ylabel="°C")
    q = p.twinx()
    q.step(plots["t"] / 60, plots["big"], label="A76", color=blue)
    q.step(plots["t"] / 60, plots["little"], label="A55", color=green)
    q.set(ylabel="MHz", ylim=(800, 2600))
    q.legend(loc="lower left", ncol=2)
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
