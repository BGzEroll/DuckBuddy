"""从板端的数值日志复算，输入仅含元数据。"""

import csv
import json
import re
import sys
import tarfile
from pathlib import Path

import numpy as np

root = Path("results/cam2")
root.mkdir(parents=True, exist_ok=True)
if len(sys.argv) > 1:
    data = Path(sys.argv[1])

    def get(name):
        return (data / name).read_text()
else:
    with tarfile.open(root / "raw.tar.xz") as t:
        raw = {f.name: t.extractfile(f).read().decode() for f in t if f.isfile()}

    def get(name):
        return raw[name]


def samples(name):
    return np.genfromtxt(
        [line for line in get(name).splitlines() if line and not line.startswith("#")],
        delimiter=",",
        names=True,
        ndmin=1,
    )


def save(name, rows):
    with (root / (name + ".csv")).open("w") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow(
                {
                    k: round(float(v), 5) if isinstance(v, (float, np.floating)) else v
                    for k, v in row.items()
                }
            )


def pct(x, q=99):
    return np.percentile(x, q)


def rate(t):
    return 1e6 / np.diff(t).mean()


def ages(clock, timestamps):
    idx = np.searchsorted(timestamps, clock, "right") - 1
    valid = (idx >= 0) & (clock < timestamps[-1])
    return (clock[valid] - timestamps[idx[valid]]) / 1e3


def video(tag):
    name = tag + ".frames"
    s = get(name)
    a = samples(name)
    irq = json.loads(get(tag + ".irq"))
    req = re.search(r"# request=(\S+) fps=(\d+) lock=(\d+) mode=(\S+)", s)
    shape = re.search(r"# actual=(\S+)", s)[1]
    count = len(a)
    mode = req[4]
    assert (a["flags"].astype(int) & 64 == 0).all(), tag
    assert irq["5900000.isp"] >= count and irq["5832000.vinc"] >= count
    assert len(re.findall("# export ", s)) == 5
    if "avc" in mode:
        assert irq["cedar_dev_ve2"] == count and min(a["avc_bytes"]) > 0
        assert "# decode_error=0 " in s and f"# decoded={shape} " in s
        assert float(re.search("chroma_tail_lt5_pct=([0-9.]+)", s)[1]) < 1, tag
    if "yolo" in mode:
        assert (
            irq["5440000.g2d"] == irq["vipcore_0"] == count and min(a["cycles"]) > 0
        ), tag
        assert int(re.search(r"planar_max_error=(\d+)", s)[1]) <= 1
        assert np.ptp(a["score_mean"][12:]) > 0.001
    if "cl" in mode:
        assert irq["pvrsrvkm"] > 0
    wall, cpu = map(int, re.search(r"# wall_ns=(\d+) cpu_ns=(\d+)", s).groups())
    gaps = int(a["seq"][-1] - a["seq"][0] + 1 - count)
    b = a[12:]
    dt = b["finish_us"] - b["driver_us"]
    thermal = samples(tag + ".csv")
    temp = max(max(thermal[k]) for k in thermal.dtype.names[1:6])
    return {
        "test": tag,
        "request": req[1],
        "req_fps": req[2],
        "isp_min": req[3],
        "size": shape,
        "mode": mode,
        "n": count,
        "seq_gaps": gaps,
        "fps": rate(b["driver_us"]),
        "wall_fps": count * 1e9 / wall,
        "dt_p99_ms": pct(np.diff(b["driver_us"])) / 1e3,
        "queue_p99_us": pct(b["mono_us"] - b["driver_us"]),
        "finish_p50_ms": np.median(dt) / 1e3,
        "finish_p99_ms": pct(dt) / 1e3,
        "finish_max_ms": dt.max() / 1e3,
        "enc_mean_ms": b["enc_us"].mean() / 1e3,
        "mbps": b["avc_bytes"].mean() * 8 * rate(b["driver_us"]) / 1e6,
        "scale_ms": b["scale_us"].mean() / 1e3,
        "rgb_ms": b["rgb_us"].mean() / 1e3,
        "hw_ms": b["hw_us"].mean() / 1e3,
        "vip_ms": b["vip_us"].mean() / 1e3,
        "cpu_pct": 100 * cpu / wall,
        "peak_C": temp / 1e3,
        "exp_ms": np.median(b["exp_num"] / b["exp_den"]) * 1e3,
        "gain": np.median(b["gain"]),
        "mean_y": b["mean_y"].mean(),
        "sd_y": b["sd_y"].mean(),
        "dark_pct": b["black_pct"].mean(),
        "tail_zero_pct": b["zero_uv"].mean(),
        "old_zero_pct": b["zero_old"].mean(),
        "ve_irq": irq["cedar_dev_ve2"],
        "vip_irq": irq["vipcore_0"],
        "g2d_irq": irq["5440000.g2d"],
        "gpu_irq": irq["pvrsrvkm"],
    }


def concurrent(tag):
    mode = json.loads(get(tag + ".status"))
    good = not any(mode["exit"].values()) and all(mode["active_at_rt_end"].values())
    a = samples(tag + ".rt")
    b = samples(tag + ".tof")
    imu = samples(tag + ".imu")
    udp = samples(tag + ".udp")
    nsi = samples(tag + ".nsi")
    clk = samples(tag + ".frames")["driver_us"]
    tr = samples(tag + ".csv")
    duration = tr["elapsed"][-1]
    busy = 100 * (tr["busy"][-1] - tr["busy"][0]) / (tr["total"][-1] - tr["total"][0])
    if good:
        assert "overrun!!!" not in get(tag + ".log")
        assert (
            imu["overruns"][-1] == imu["overruns"][0]
            and imu["errors"][-1] == imu["errors"][0]
        )
        assert (udp["ns"] > 0).any()
    if tag == "policy":
        assert float(re.search(r"maxerr=([0-9e.+-]+)", get(tag + ".rt"))[1]) < 1e-5
    return dict(
        test=tag,
        all_active=int(good),
        duration_s=duration,
        busy_pct=busy,
        rt_n=len(a),
        wake_p99_us=pct(a["wake_ns"]) / 1000,
        wake_p999_us=pct(a["wake_ns"], 99.9) / 1000,
        finish_p99_us=pct(a["finish_ns"]) / 1000,
        finish_p999_us=pct(a["finish_ns"], 99.9) / 1000,
        max_us=max(a["finish_ns"]) / 1000,
        miss=sum(a["finish_ns"] >= 1e6),
        tof_n=len(b),
        tof_hz=rate(b["ready_ns"] / 1000),
        tof_gaps=sum(np.diff(b["seq"]) % 128 != 4),
        tof_age_p99_ms=pct(ages(clk, (b["ready_ns"] + b["read_ns"]) / 1000)),
        imu_n=len(imu),
        imu_p99_ms=pct(imu["rtt_ns"]) / 1e6,
        imu_age_p99_ms=pct(ages(clk, (imu["start_ns"] + imu["rtt_ns"]) / 1000))
        if good
        else "",
        udp_n=len(udp),
        udp_timeouts=sum(udp["ns"] < 0),
        udp_p99_ms=pct(udp["ns"][udp["ns"] > 0]) / 1e6,
        **{
            k + "_MBps": np.median(nsi[k]) * 0.01024
            for k in ("isp", "csi", "ve2", "npu", "g2d", "total")
        },
    )


tags = [
    "auto",
    "rate15",
    "rate60",
    "vga",
    "maxsize",
    "hd",
    "enc",
    "npu",
    "serial",
    "gpu",
    "pipe720",
    "pipe1080",
]
rigs = ["little", "full", "policy"]
if len(sys.argv) > 2:
    rigs = sys.argv[2:]
videos = [video(tag) for tag in tags + rigs]
save("video", videos)
if rigs:
    save("rig", [concurrent(tag) for tag in rigs])
print("verified", len(videos), "runs,", sum(r["n"] for r in videos), "frames")

if len(sys.argv) == 1:
    trials = []
    for name in ("dynqos", "perfqos", "perf", "big", "small", "mid"):
        idle = json.loads(get(name + ".idle"))
        a = samples(name + ".imu")
        event = re.search(
            r"seq=(\d+) received=0 dt_ns=(\d+) irq=\d+ overruns=(\d+) errors=(\d+)",
            get(name + ".log"),
        )
        assert bool(idle["exit"]) == bool(event)
        end = int(event[3]) if event else int(a["overruns"][-1])
        trials.append(
            {
                "test": name,
                "accepted": len(a),
                "failed_seq": int(event[1]) if event else "",
                "new_overruns": end - int(a["overruns"][0]),
                "median_us": np.median(a["rtt_ns"]) / 1e3,
                "p99_us": pct(a["rtt_ns"]) / 1e3 if len(a) > 100 else "",
                **idle,
            }
        )
    save("uart", trials)
    assert samples("duck-old.csv")["uv_tail_zero_pct"][-1] == 100
    assert samples("duck-fixed.csv")["uv_tail_zero_pct"][-1] == 0
    assert len(samples("check-tof.csv")) == 10
    assert len(samples("check-imu.csv")) == 25
    assert all(r["seq_gaps"] == 0 for r in videos if r["test"] in ["full", "policy"])
    assert all(concurrent(tag)["all_active"] for tag in ["full", "policy"])
