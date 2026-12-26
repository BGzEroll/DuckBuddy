"""Decode the temporary raw payload on the host, independently of the PDB."""
import csv
import json
import math
import statistics
import struct
import sys
from pathlib import Path

folder = Path(sys.argv[1])
g = 9.80665


def load(name):
    return [json.loads(line) for line in (folder / f"{name}.jsonl").read_text().splitlines()]


def quat(row):
    x, y, z = struct.unpack("<3e", struct.pack("<3H", *row[7:10]))
    s = x * x + y * y + z * z
    assert 0 < s <= 1.02
    return math.sqrt(max(0, 1 - s)), x, y, z


def tilt(q):
    # For the y,x,-z mount the body z projection is the negative of sensor z.
    w, x, y, z = q
    return math.degrees(math.acos(2 * (x * x + y * y) / math.hypot(*q) ** 2 - 1))


def summary(name, vectors, quats=()):
    lengths = [math.hypot(*v) for v in vectors]
    mean = statistics.mean(lengths)
    columns = [*map(statistics.mean, zip(*vectors)), mean, statistics.stdev(lengths), mean / g]
    angle = round(statistics.mean(map(tilt, quats)), 3) if quats else ""
    writer.writerow([name, len(lengths), *(round(x, 6) for x in columns), angle])


def production(name):
    samples = load(name)
    assert all(s["status"] == 3 for s in samples)
    summary(name, [s["axes"]["accel"] for s in samples], [s["fusion"]["q"] for s in samples])


rows = load("upstream")
assert all(r[13:27] == [112, 6, 6, 68, 0, 0, 2, 0, 1, 0, 0, 0, 0, 0] for r in rows)
assert all(r[27:] == rows[0][27:] and r[57:] == [6, 0, 0, 0, 10] for r in rows)
assert all(a[1] < b[1] for a, b in zip(rows, rows[1:]))
base = [rows[0][i:i+3] for i in range(27, 57, 3)]
with (folder / "raw.csv").open("w", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow("fs_g,sequence,ax,ay,az,gx,gy,gz,qx_f16_bits,qy_f16_bits,qz_f16_bits".split(","))
    for i, xyz in enumerate(base):
        writer.writerow([2, i, *xyz, *([""] * 6)])
    for r in rows:
        writer.writerow([4, r[1], *r[10:13], *r[4:10]])
with (folder / "summary.csv").open("w", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow("run,n,ax_ms2,ay_ms2,az_ms2,norm_ms2,sd_ms2,norm_g,tilt_deg".split(","))
    production("before")
    summary("accel_only_2g", [[a * 0.000061 * g for a in v] for v in base])
    summary("author_4g", [[a * 0.000122 * g for a in r[10:13]] for r in rows], list(map(quat, rows)))
    production("after")
print((folder / "summary.csv").read_text(), end="")
