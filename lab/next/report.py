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


def complete(k):
    text = get(k)
    if k.startswith("soak/") and not text.endswith("\n"):
        return text[: text.rfind("\n") + 1]
    return text


def fields(k):
    text = complete(k)
    header = next(x for x in text.splitlines() if not x.startswith("#"))
    a = np.loadtxt(
        io.StringIO(text[text.index(header) + len(header) :]), delimiter=",", ndmin=2
    )
    return dict(zip(header.split(","), a.T))


def uart(name, k):
    txt = complete(k)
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
        "hw": int(u["hw"].sum()),
        "sw": int(u["sw"].sum()),
        "framing": int(u["fe"].sum()),
        "parity": int(u["pe"].sum()),
        "breaks": int(u["brk"].sum()),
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
        "rate_hz": 1e9 / np.diff(u["issue_ns"][ok]).mean() if valid > 2 else "",
        "interval_max_us": np.diff(u["issue_ns"][ok]).max() / 1e3 if valid > 2 else "",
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
    assert len(t["ready_ns"]) == meta.get("tof_count", (seconds + 10) * 15)
    assert frames == (seconds + 6) * 30
    assert len(sd["ns"]) == (seconds + 7) * 10
    assert not meta.get("early", {})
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
            "miss": np.count_nonzero(period_end >= 1000),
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
            "board_busy_pct": np.ptp(thermal["busy"]) * 100 / np.ptp(thermal["total"]),
            "video_mbps": np.sum(cam["avc_bytes"]) * 8 * agg["fps"] / frames / 1e6,
            "buffer_errors": np.count_nonzero(cam["flags"].astype(int) & 64),
            "zero_uv_max_pct": cam["zero_uv"].max(),
            "planar_checks": len(errors),
            "planar_max_err": max(errors),
            "frames": frames,
            "nms_in": sum(cam["proposed"]),
            "nms_out": sum(cam["kept"]),
            "npu_us": np.mean(cam["hw_us"]),
            "enc_us": np.mean(cam["enc_us"]),
            "xrun": len(re.findall(r"(?:underrun|overrun)!!!", log)),
            "tof_hz": 1e9 / np.diff(t["ready_ns"]).mean(),
            "tof_count": len(t["seq"]),
            "tof_read_p99_ms": np.percentile(t["read_ns"], 99) / 1e6,
            "tof_interval_max_ms": np.diff(t["ready_ns"]).max() / 1e6,
            "tof_status5_pct": 100
            * np.mean([v == 5 for k, v in t.items() if k.startswith("status")]),
            "tof_seq_gaps": sum(np.diff(t["seq"]) % 128 != 4),
            "net_sent": (seconds + 7) * 100,
            "net_unique": len(np.unique(udp["seq"])),
            "net_out_of_order": np.count_nonzero(np.diff(udp["seq"]) < 0),
            "net_p50_ms": np.median(udp["rtt_ns"]) / 1e6,
            "net_p99_ms": np.percentile(udp["rtt_ns"], 99) / 1e6,
            "net_max_ms": max(udp["rtt_ns"]) / 1e6,
            "net_p999_ms": np.percentile(udp["rtt_ns"], 99.9) / 1e6,
            "net_over_25ms": np.count_nonzero(udp["rtt_ns"] > 25e6),
            "net_max_seq": int(udp["seq"][np.argmax(udp["rtt_ns"])]),
            "nonzero_uv_zero_ratio_frames": np.count_nonzero(cam["zero_uv"]),
            "uv_zero_max_after_12_pct": max(cam["zero_uv"][12:]),
            "read_p99_us": np.percentile(sd["read_us"], 99),
            "read_max_us": max(sd["read_us"]),
            "sync_p99_us": np.percentile(sd["write_sync_us"][::30], 99),
            "sync_max_us": max(sd["write_sync_us"]),
            "sdio_events": log.count("SDIO retune warning"),
            "total_p99_MBps": np.percentile(pmu["total"], 99) * 0.01024,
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
        limits = [
            (-1, 1014000, 1196000) if meta["tuned"] == 2 else (-1, 1794000, 2002000)
        ] + sorted(transitions)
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

# 首次长测被监督进程打断。只统计写到换行的记录，不将缺失后半段的周期拼接到复测。
if "soak/failed.txt" in names:
    cam = fields("soak/frames")
    period = fields("soak/period")
    tof = fields("soak/tof")
    thermal = fields("soak/temp.csv")
    row, u = uart("soak_partial", "soak/uart")
    serial.append(row)
    vt = cam["driver_us"] / 1e6
    ut = u["issue_ns"] / 1e9
    dt = tof["ready_ns"] / 1e9
    finish = period["finish_ns"] / 1e3
    seq = cam["seq"]
    rt = np.max(
        [x for name, x in thermal.items() if name.endswith("_thermal_zone")], axis=0
    )
    print(
        "soak: retained common camera/UART/ToF window",
        min(vt[-1], ut[-1], dt[-1]) - max(vt[0], ut[0], dt[0]),
    )
    partial = []
    cuts = [(vt[0], 1794000, 2002000)]
    for name in ["thermal-step.txt", "third-step.txt"]:
        for line in get("soak/" + name).splitlines():
            at, temp, little, big = line.split()
            if temp != "restore":
                cuts.append((int(at) / 1e9, int(little), int(big)))
    for i, (start, little, big) in enumerate(cuts):
        end = cuts[i + 1][0] if i + 1 < len(cuts) else vt[-1] + 0.000001
        selected = (vt >= start) & (vt < end)
        window = seq[selected]
        partial.append(
            {
                "limits_mhz": f"{little // 1000}/{big // 1000}",
                "seconds": end - start,
                "frames": len(window),
                "gaps": int(np.ptp(window) + 1 - len(window)),
                "fps": 1 / np.diff(vt[selected]).mean(),
                "npu_mean_us": cam["hw_us"][selected].mean(),
                "video_p99_ms": np.percentile(
                    (cam["finish_us"] - cam["driver_us"])[selected], 99
                )
                / 1000,
                "uart_p99_us": np.percentile(
                    u["rtt_ns"][(ut >= start) & (ut < end)], 99
                )
                / 1000,
            }
        )
    save("interrupted", partial)
    save(
        "partial",
        [
            {
                "available": len(finish),
                "expected": 1860000,
                "miss_in_saved": np.count_nonzero(finish >= 1000),
                **stats("saved_us", finish),
                "frames": len(vt),
                "gaps": int(np.ptp(seq) + 1 - len(seq)),
                "uart": len(ut),
                "tof": len(dt),
                "tof_hz": 1 / np.diff(dt).mean(),
                "tof_gaps": np.count_nonzero(np.diff(tof["seq"]) % 128 != 4),
                "overlap_s": min(vt[-1], ut[-1], dt[-1]) - max(vt[0], ut[0], dt[0]),
                "sampled_max_c": rt.max() / 1000,
            }
        ],
    )

storage = []
for name in sorted(names):
    if not (name.startswith("disk-") and name.endswith(".rt")):
        continue
    period = fields(name)
    finish = period["finish_ns"] / 1e3
    assert np.all(period["cpu"] == 7) and len(finish) == 15000
    io_log = name[:-3] + ".io.txt"
    io_rows = (
        re.findall(
            r"test=(\d+) ([.\d]+) MiB/s ([.\d]+) IOPS max_ms=([.\d]+)", get(io_log)
        )
        if io_log in names
        else []
    )
    storage.append(
        {
            "case": name[:-3],
            "n": len(finish),
            "miss": np.count_nonzero(finish >= 1000),
            **stats("finish_us", finish),
            "seq_MiBs": np.mean([float(v) for k, v, _, _ in io_rows if k == "1"])
            if io_rows
            else "",
            "random_iops": np.mean([float(v) for k, _, v, _ in io_rows if k == "2"])
            if io_rows
            else "",
            "max_read_ms": max((float(v) for _, _, _, v in io_rows), default=""),
        }
    )
save("disk", storage)

video = []
for name in sorted(names):
    if not name.endswith(".frames"):
        continue
    tag = name[:-7]
    cam = fields(name)
    txt = get(name)
    seq = cam["seq"]
    wall, cpu = map(int, re.search(r"wall_ns=(\d+) cpu_ns=(\d+)", txt).groups())
    irq = json.loads(get(tag + ".irq"))
    assert irq["vipcore_0"] == irq["5440000.g2d"] == irq["cedar_dev_ve2"] == len(seq)
    assert (irq["pvrsrvkm"] > 0) == ("+vk" in txt)
    assert np.min(cam["cycles"]) > 0 and np.min(cam["avc_bytes"]) > 0
    assert "# decode_error=0" in txt
    check = [int(n) for n in re.findall(r"planar_max_error=(\d+)", txt)]
    assert max(check) <= 1
    age = []
    mae = peak = ""
    if tag.startswith("grid-"):
        sync = "sync" in tag
        rows = re.findall(
            r"# (?:sync|overlay) frame=(\d+) depth=(\d+) age_us=(-?\d+)", txt
        )
        age = [int(v) for _, _, v in rows]
        if sync:
            times = fields(tag + ".tof")
            rows = re.findall(r"# sync frame=(\d+) depth=(\d+) age_us=(-?\d+)", txt)
            age = [int(v) for _, _, v in rows]
            assert len(rows) == len(seq)
            ready = (times["ready_ns"] + times["read_ns"]) // 1000
            stamps = cam["driver_us"]
            for frame, depth, latency in rows:
                assert (
                    stamps[int(frame) - 1] - ready[int(depth) - 1] == int(latency) >= 0
                )
        assert re.findall(r"bad=(\d+)", txt) == ["0"] * (len(seq) // 30)
        mae, peak = re.search(r"decoded_grid_mae=([.\d]+) peak=(\d+)", txt).groups()
    video.append(
        {
            "test": tag,
            "frames": len(seq),
            "gaps": int(np.ptp(seq) + 1 - len(seq)),
            "fps": 1e6 / np.diff(cam["driver_us"]).mean(),
            "cpu_pct": 100 * cpu / wall,
            "post_us": cam["post_us"].mean() if "post_us" in cam else "",
            "proposed": int(np.sum(cam["proposed"])) if "proposed" in cam else "",
            "kept": int(np.sum(cam["kept"])) if "kept" in cam else "",
            "rgb_us": cam["rgb_us"].mean(),
            "vip_us": cam["vip_us"].mean(),
            "scale_us": cam["scale_us"].mean(),
            **stats("video_ms", (cam["finish_us"] - cam["driver_us"]) / 1000),
            "depth_checks": len(age),
            "depth_max_us": max(age, default=""),
            "decoded_mae": mae,
            "decoded_peak": peak,
        }
    )
save("video", video)
audio = []
for name in ["echo128.txt", "echo256.txt"]:
    if name not in names:
        continue
    for line in get(name).splitlines():
        if line.startswith("result "):
            _, mic, algorithm, taps, _, db, _, cpu, _, p99 = line.split()
            audio.append(
                {
                    "period": name[4:7],
                    "mic": mic,
                    "method": algorithm,
                    "taps": taps,
                    "attenuation_db": db,
                    "cpu_pct": cpu,
                    "p99_us": p99 if algorithm == "speex" else "",
                }
            )
save("audio", audio)


# 同一 policy 的通知窗口串行，在内核和周期程序中都用 CLOCK_MONOTONIC。
dvfs = []
radio = []
matches = []
for name in sorted(names):
    if name.startswith("opp-") and name.endswith(".rt"):
        tag = name[:-3]
        evt = fields(tag + ".events.csv")
        period = fields(name)
        latency = period["finish_ns"] / 1000
        first = int(re.search(r"first_due_ns=(\d+)", get(name))[1])
        due = first + np.arange(len(latency)) * 1_000_000
        assert len(due) == 15000 and len(evt["begin_ns"]) < 16384
        late = latency >= 1000
        tail = latency >= 500
        overlap = np.zeros(len(due), dtype=bool)
        core7 = np.zeros(len(due), dtype=bool)
        for a, b, c in zip(evt["begin_ns"], evt["end_ns"], evt["enter_cpu"]):
            i, j = due.searchsorted([a, b])
            overlap[i:j] = True
            if c == 7:
                core7[i:j] = True
        dvfs.append(
            {
                "test": tag,
                "n": len(due),
                "transitions": len(evt["begin_ns"]),
                "entered_on_7": int(np.sum(evt["enter_cpu"] == 7)),
                "cpu_changed": int(np.sum(evt["enter_cpu"] != evt["leave_cpu"])),
                "due_in_transition": int(overlap.sum()),
                "due_in_cpu7_transition": int(core7.sum()),
                "tail_500us": int(tail.sum()),
                "tail_500us_in_transition": int(np.sum(tail & overlap)),
                "tail_500us_on7": int(np.sum(tail & core7)),
                "miss": int(late.sum()),
                "miss_in_transition": int(np.sum(late & overlap)),
                "miss_on7": int(np.sum(late & core7)),
                **stats("finish_us", latency),
            }
        )
    if name.startswith("radio-") and name.endswith(".net.csv"):
        data = fields(name)
        n = len(np.unique(data["seq"]))
        tag = name[:-8]
        radio.append(
            {
                "test": tag,
                "unique": n,
                "lost": 2000 - n,
                "reports": int(re.search(r"reports=(\d+)", get(tag + ".txt"))[1])
                if tag + ".txt" in names
                else "",
                **stats("rtt_ms", data["rtt_ns"] / 1e6),
            }
        )
    if (
        re.match(r"(?:match|packed)[56]\.result$", name)
        and get(name[:-7] + ".code").strip() == "0"
    ):
        data = fields(name)
        assert not any(
            data[k].max() for k in ["bad_matrix", "bad_indices", "bad_labels"]
        )
        assert json.loads(get(name[:-7] + ".irq"))["pvrsrvkm"] > 0
        for size in np.unique(data["n"]):
            selected = data["n"] == size

            def us(col, sel=selected, data=data):
                return data[col + "_ns"][sel] / 1e3

            gpu = us("upload") + us("compute") + us("read")
            matches.append(
                {
                    "core": int(data["core"][0]),
                    "layout": "packed" if name.startswith("packed") else "base",
                    "n": int(size),
                    "samples": len(gpu),
                    "neon_us": np.median(us("neon")),
                    "upload_us": np.median(us("upload")),
                    "compute_us": np.median(us("compute")),
                    "read_us": np.median(us("read")),
                    "speedup": np.median(us("neon")) / np.median(gpu),
                    **stats("gpu_total_us", gpu),
                }
            )
save("switching", dvfs)
save("radio", radio)
save("matching", matches)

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
        passed = valid <= (0.001 if op == "f16" else 1e-5)
        rate = (
            size * 512 * (2 if op == "f16" else 1) / np.median(compute) / 1000
            if op.startswith("f") and passed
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
                "passed": int(passed),
                "rounding": "rtz"
                if file == "bench-cl-rtz.result"
                else "rte"
                if op == "f16"
                else "",
                "GFLOPS": rate,
                "upload_us": np.median(upload),
                "download_us": np.median(download),
                "end_to_end_per_op_us": np.median(
                    compute + (upload + download) / int(batch)
                ),
                "end_to_end_p99_us": np.percentile(
                    compute + (upload + download) / int(batch), 99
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
    from plot import timeline

    timeline(plots)
