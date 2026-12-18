"""从 monitor.py --record 的原始流生成按秒统计，跳过首尾不完整的窗口。"""
import csv
import math
from pathlib import Path
import statistics
import sys

from monitor import AXES, FUSION, CLOCK, STATUS, SERVO, records


def delta(a, b):
    return ((a - b + 2**31) % 2**32) - 2**31


def clock_fit(sync):
    # 以该秒内的第一对时钟为原点，避免 TIM2 回绕。拟合两个时钟的相对频率和相位。
    t0, c0 = sync[0]
    x = [delta(t, t0) for t, _ in sync]
    y = [delta(c, c0) for _, c in sync]
    k, b = statistics.linear_regression(x, y)
    return t0, c0, k, b


def analyze(path):
    last = {}
    batches = {AXES: [], FUSION: [], CLOCK: []}
    index = 0
    with open(path, "rb") as source:
        for kind, fine, data in records(source.read):
            if kind == SERVO:
                continue
            if kind != STATUS:
                batches[kind].append(data)
                continue
            if index:
                row = dict(run=Path(path).stem, sec=index, fine=fine, **data._asdict())
                row["cpu_pct"] = 100*(1-data.idle/data.period)
                row["irq_pct"] = 100*(data.timer+data.dma)/data.period if data.irq_count else ""
                transfers = data.bursts*(1+7*data.words) + data.checks*3 + len(batches[CLOCK])*5
                row["spi_pct"] = 100*transfers*64/data.period
                row["empty_pct"] = 100*data.empty/(data.words*data.bursts)
                fit = clock_fit(batches[CLOCK]) if len(batches[CLOCK]) >= 2 else None
                if fit:
                    t0, c0, k, b = fit
                    row["ticks_per_mcu_sec"] = 64_000_000/k
                for sensor, name in [(AXES, "six"), (FUSION, "sflp")]:
                    samples = batches[sensor]
                    row[name+"_received"] = len(samples)
                    step = data.step * (1 if sensor == AXES else 2) * data.divider
                    stamps = [s[0] for s in samples]
                    if sensor in last:
                        stamps.insert(0, last[sensor])
                    intervals = [b-a for a,b in zip(stamps, stamps[1:])]
                    row[name+"_breaks"] = sum(v != step for v in intervals)
                    if intervals:
                        row[name+"_min_ticks"] = min(intervals)
                        row[name+"_max_ticks"] = max(intervals)
                    if fit and samples:
                        us = sorted((delta(c, c0) - (k*delta(t, t0) + b))/64 for t, c, *_ in samples)
                        row[name+"_us"] = statistics.mean(us)
                        row[name+"_std_us"] = statistics.pstdev(us)
                        row[name+"_p99_us"] = us[math.ceil(0.99*len(us))-1]
                        row[name+"_max_us"] = us[-1]
                yield {key: round(v, 5) if isinstance(v, float) else v for key, v in row.items()}
            for sensor in (AXES, FUSION):
                if batches[sensor]:
                    last[sensor] = batches[sensor][-1][0]
            for batch in batches.values():
                batch.clear()
            index += 1


if __name__ == "__main__":
    rows = [row for path in sys.argv[1:] for row in analyze(path)]
    writer = csv.DictWriter(sys.stdout, dict.fromkeys(k for row in rows for k in row), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
