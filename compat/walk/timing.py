"""Summarise one optional robotd trace. All durations in milliseconds."""

import itertools
import json
import statistics
import sys
from pathlib import Path


def report(name, values):
    x = sorted(v / 1e6 for v in values)
    print(
        f"{name:18} {statistics.mean(x):9.4f} {x[int(0.99 * len(x))]:9.4f} {x[-1]:9.4f}"
    )


with Path(sys.argv[1]).open() as f:
    header = json.loads(next(f))
    frames = [json.loads(line) for line in f]
if "sample" in frames[0]:
    mode = "Shadow"
    frames = [
        {
            "start": s["start_ns"],
            "servo": s["servo_done_ns"],
            "imu": s["finish_ns"],
            "stage": r["shadow"]["stage_ns"],
            "end": r["end_ns"],
            "age_us": [(s["granted"] - v) % 2**32 for v in s["published"]],
        }
        for r in frames
        if (s := r["sample"]) and r["shadow"]
    ]
else:
    mode = "控制线程"
    frames = [r for r in frames if r["stage"][1]]
if not frames:
    raise SystemExit("没有推理帧")
print(mode, len(frames), "帧")
print("ms                      mean       P99       max")
for name, start, end in [
    ("servo", "start", "servo"),
    ("imu", "servo", "imu"),
    ("total", "start", "end"),
]:
    report(name, (r[end] - r[start] for r in frames))
for i, name in enumerate(["axes age at PDB", "SFLP age at PDB"]):
    report(name, (r["age_us"][i] * 1000 for r in frames))
for i, name in enumerate(["observation", "inference", "policy output"]):
    report(name, (r["stage"][i] for r in frames))
if mode != "Shadow":
    report("safety + write", (r["end"] - r["write"] for r in frames))
periods = [r["start"] - p["start"] for p, r in itertools.pairwise(frames)]
if periods:
    report("period", periods)
    report("abs jitter", (abs(v - 20_000_000) for v in periods))
print("单帧用时超过 20 ms", sum(r["end"] - r["start"] > 20_000_000 for r in frames))
