"""Offline, recomputable timing and data-quality report. Times are in microseconds."""

import csv
import gzip
import json
import math
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path


def dist(values):
    v = sorted(values)
    return dict(
        mean=statistics.fmean(v),
        min=v[0],
        **{
            k: v[math.ceil(q * len(v)) - 1]
            for k, q in [("p50", 0.5), ("p95", 0.95), ("p99", 0.99), ("p999", 0.999)]
        },
        max=v[-1],
    )


def rows(path):
    with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
        if ".csv" in path.suffixes:
            for r in csv.DictReader(f):
                data = bytes.fromhex(r.pop("feedback"))
                row = {
                    k: float(v) if "." in v or "e" in v else int(v)
                    for k, v in r.items()
                }
                width = len(data) // 15
                row["invalid"] = int(
                    any(
                        int.from_bytes(data[i : i + 2], "little") > 4095
                        or width == 15
                        and (data[i + 8] or data[i + 9])
                        for i in range(0, len(data), width or 1)
                    )
                )
                yield row
        else:
            boot = json.loads(next(f))
            assert boot["source"] == "physical" and not boot["configuration_written"]
            for line in f:
                record = json.loads(line)
                s, sh = record["sample"], record["shadow"]
                assert s["direct"]
                yield dict(
                    start=s["start_ns"],
                    end=s["finish_ns"],
                    result=record["end_ns"],
                    tick_us=s["tick_us"],
                    snapshot=s["granted"],
                    at=s["ticks"][0],
                    ft=s["ticks"][1],
                    ap=s["published"][0],
                    fp=s["published"][1],
                    **{"as": s["imu_seq"][0]},
                    fs=s["imu_seq"][1],
                    adt=s["dt"][0],
                    fdt=s["dt"][1],
                    ax=s["accel"][0],
                    ay=s["accel"][1],
                    az=s["accel"][2],
                    gx=s["gyro"][0],
                    gy=s["gyro"][1],
                    gz=s["gyro"][2],
                    qw=s["q"][0],
                    qx=s["q"][1],
                    qy=s["q"][2],
                    qz=s["q"][3],
                    seq=s["seq"],
                    request=s["request"],
                    tick=s["tick"],
                    inference=sh["stage_ns"][1] if sh else None,
                    invalid=(
                        s["written"] != 0
                        or s["updated"] != 32767
                        or s["slow_mask"] == 0
                        or any(s["queued"])
                        or any(s["status"])
                        or (
                            sh is not None
                            and (
                                not record["ready"]
                                or len(sh["obs"]) != 61
                                or len(sh["action"]) != 14
                                or not all(
                                    map(
                                        math.isfinite,
                                        sh["obs"] + sh["action"] + sh["virtual"],
                                    )
                                )
                            )
                        )
                    ),
                )


def measure(path, hz):
    timing, errors = defaultdict(list), Counter()
    previous = None
    period = 1e9 / hz
    imu = {"a": 0, "f": 0}
    count = 0
    for r in rows(path):
        count += 1
        if not previous:
            first = r
        duration = (r["end"] - r["start"]) / 1000
        timing["transaction_us"].append(duration)
        finished = r.get("result", r["end"])
        latency = (finished - r["start"]) / 1000
        timing["end_to_end_us"].append(latency)
        margin = (r.get("scheduled", r["start"]) + period - finished) / 1000
        timing["margin_us"].append(margin)
        errors["overdue"] += int(margin < 0)
        errors["invalid"] += int(r["invalid"] or r.get("status", 0) not in (0, 3))
        if "scheduled" in r:
            timing["wake_us"].append((r["start"] - r["scheduled"]) / 1000)
            timing["servo_us"].append((r["servo"] - r["start"]) / 1000)
        if r.get("inference") is not None:
            timing["inference_us"].append(r["inference"] / 1000)
        for key in ["ax", "ay", "az", "gx", "gy", "gz"]:
            timing[key].append(r[key])
        timing["norm"].append(math.hypot(*(r["q" + k] for k in "wxyz")))
        if previous:
            diff = r["start"] - previous["start"]
            timing["jitter_abs_us"].append(abs(diff - period) / 1000)
            if "seq" in r:
                errors["missing_seq"] += (r["seq"] - previous["seq"] - 1) % 2**32
                errors["request_gap"] += int(
                    (r["request"] - previous["request"]) % 65536
                    != (r["tick"] - previous["tick"]) % 65536
                )
            else:
                errors["skipped_slots"] += (
                    round((r["scheduled"] - previous["scheduled"]) / period) - 1
                )
            errors["long_interval"] += int(diff >= 1.5 * period)
        for k in imu:
            age = (r["snapshot"] - r[k + "p"]) % 2**32
            timing[k + "_age_us"].append(age)
            timing[k + "_age_upper_us"].append(age + latency)
            timing[k + "_dt_us"].append(r[k + "dt"] * 1e6)
            errors[k + "_stale"] += age > (3000 if k == "a" else 6000)
            if previous:
                step = (r[k + "s"] - previous[k + "s"]) % 2**32
                ticks = r[k + "t"] - previous[k + "t"]
                imu[k] += step
                errors[k + "_frozen"] += int(
                    not 0 < step < 2**31
                    or ticks <= 0
                    or not 0 < (r[k + "p"] - previous[k + "p"]) % 2**32 < 2**31
                )
                errors[k + "_ticks"] += int(ticks != step * (46 if k == "a" else 92))
        previous = r
    seconds = (previous["start"] - first["start"]) / 1e9
    return {
        "samples": count,
        "inferences": len(timing.get("inference_us", [])),
        "seconds": seconds,
        "hz": (count - 1) / seconds,
        "target": hz,
        "imu_hz": {k: v / seconds for k, v in imu.items()},
        "errors": errors,
        "metrics": {k: dist(v) for k, v in timing.items()},
    }


def resources(path):
    with open(path) as f:
        data = [json.loads(line) for line in f]
    elapsed = data[-1]["t"] - data[0]["t"]
    return {
        "seconds": elapsed,
        "cpu_cores": (data[-1]["cpu"] - data[0]["cpu"]) / elapsed,
        "dma_irq_hz": (data[-1]["irq"] - data[0]["irq"]) / elapsed,
        "camera_samples": sum(r.get("camera", False) for r in data),
        "peak_mC": max(r["temp"] for r in data),
        "cpu_freq_khz": [sorted({r["khz"][k] for r in data}) for k in (0, 1)],
        "ipc_age_us": dist([r["age"] for r in data]) if "age" in data[0] else None,
        "ipc_unhealthy": sum(not r.get("health", True) for r in data),
        "missed": data[-1].get("loop", {}).get("missed"),
    }


if __name__ == "__main__":
    report = measure(Path(sys.argv[1]), int(sys.argv[2]))
    if len(sys.argv) > 3:
        report["monitor"] = resources(sys.argv[3])
    print(json.dumps(report, indent=2, allow_nan=False))
