"""从 monitor.py --record 的原始流生成按秒统计，跳过首尾不完整的窗口。"""
import csv
import math
from pathlib import Path
import statistics
import sys

from monitor import AXES, FUSION, CLOCK, STATUS, records


def delta(a, b):
    return ((a - b + 2**31) % 2**32) - 2**31


def rates(samples, sync):
    # 以该秒内的第一对时钟为原点，避免 TIM2 回绕。拟合两个时钟的相对频率和相位。
    t0, c0 = sync[0]
    x = [delta(t, t0) for t, _ in sync]
    y = [delta(c, c0) for _, c in sync]
    k, b = statistics.linear_regression(x, y)
    return [(delta(c, c0) - (k*delta(t, t0) + b))/64 for t, c, *_ in samples]


def analyze(path):
    last = {}
    losses = {AXES: 0, FUSION: 0}
    batches = {AXES: [], FUSION: [], CLOCK: []}
    index = 0
    with open(path, "rb") as source:
        for kind, fine, data in records(source.read):
            if kind != STATUS:
                batches[kind].append(data)
                if kind in losses:
                    if kind in last and data[0] - last[kind] != 48*kind:
                        losses[kind] += 1
                    last[kind] = data[0]
                continue
            if index:
                row = dict(run=Path(path).stem, sec=index, fine=fine, **data._asdict())
                row["cpu_pct"] = 100*(1-data.idle/data.period)
                row["irq_pct"] = 100*(data.timer+data.dma)/data.period if data.irq_count else ""
                for sensor, name in [(AXES, "six"), (FUSION, "sflp")]:
                    samples = batches[sensor]
                    row[name+"_received"] = len(samples)
                    row[name+"_breaks"] = losses[sensor]
                    if len(batches[CLOCK]) >= 2 and samples:
                        us = sorted(rates(samples, batches[CLOCK]))
                        row[name+"_us"] = statistics.mean(us)
                        row[name+"_std_us"] = statistics.pstdev(us)
                        row[name+"_p99_us"] = us[math.ceil(0.99*len(us))-1]
                        row[name+"_max_us"] = us[-1]
                yield {key: round(v, 5) if isinstance(v, float) else v for key, v in row.items()}
            for batch in batches.values():
                batch.clear()
            losses = {AXES: 0, FUSION: 0}
            index += 1


if __name__ == "__main__":
    rows = [row for path in sys.argv[1:] for row in analyze(path)]
    writer = csv.DictWriter(sys.stdout, dict.fromkeys(k for row in rows for k in row), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
