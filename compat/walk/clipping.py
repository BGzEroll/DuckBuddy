"""Summarize a duck capture file. Distinguish r16 Safety and local travel."""

import argparse
import json
import math
import statistics
from collections import Counter
from pathlib import Path


def summarize(path, phase):
    last = None
    phases = Counter()
    limits = {}
    elapsed = []
    for line in path.open():
        f = json.loads(line)
        t, o = f["trace"], f["output"]
        if not t or not o or t["seq"] == last:
            continue
        last = t["seq"]
        name = t["policy"]
        phases[name] += 1
        if phase and name != phase:
            continue
        elapsed.append(t["elapsed_us"] / 1000)
        for i, sid in enumerate(f["ids"]):
            if sid not in f["torque_ids"]:
                continue
            key = "接管插值" if f["bracing"] else "本机行程"
            for reason, a, b in [
                ("r16", t["author"], o["safe"]),
                (key, o["safe"], o["bounded"]),
            ]:
                d = abs(a[i] - b[i])
                if d > 1e-8:
                    info = limits.setdefault((sid, reason), [0, 0.0])
                    info[0] += 1
                    info[1] = max(info[1], math.degrees(d))
    print("策略采样", dict(phases))
    if elapsed:
        elapsed.sort()
        print(
            f"采样至写完 {len(elapsed)} 帧 ms 均值 {statistics.mean(elapsed):.2f} P99 {elapsed[int(0.99 * len(elapsed))]:.2f} 最大 {elapsed[-1]:.2f}"
        )
    print("ID  来源  帧数  最大改变量°")
    for (sid, reason), (n, peak) in sorted(limits.items()):
        print(sid, reason, n, round(peak, 2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("path", type=Path)
    p.add_argument("--phase")
    args = p.parse_args()
    summarize(args.path, args.phase)
