#!/usr/bin/env python3
"""Stationary six-face calibration diagnostics, no changes to online fusion."""

import argparse
import csv
import gzip
import json
import math
import statistics
from pathlib import Path

G = 9.80665
FACES = ["plus_x", "minus_x", "plus_y", "minus_y", "flipped", "unloaded"]


def mean(vectors):
    return [statistics.fmean(x) for x in zip(*vectors, strict=True)]


def angle(a, b):
    return math.degrees(
        math.acos(
            max(
                -1,
                min(
                    1,
                    sum(x * y for x, y in zip(a, b))
                    / (math.hypot(*a) * math.hypot(*b)),
                ),
            )
        )
    )


def fit(data):
    # Each opposed pair is an independent reference. Do not assume an
    # off-axis component in a single pose is a measured bias.
    bias = []
    sensitivity = []
    for i in range(3):
        hi, lo = (data[k][i] for k in FACES[2 * i : 2 * i + 2])
        bias.append((hi + lo) / 2)
        sensitivity.append((hi - lo) / (2 * G))
    if min(sensitivity) < 0.8 or max(sensitivity) > 1.2:
        raise ValueError("wrong face or scale")

    def correct(x):
        return [(v - b) / k for v, b, k in zip(x, bias, sensitivity)]

    return dict(
        midpoints=bias,
        gain=sensitivity,
        corrected_norms={k: math.hypot(*correct(v)) for k, v in data.items()},
    ), correct


def readings(path):
    op = gzip.open if path.name.endswith(".gz") else open
    with op(path, "rt") as f:
        info = json.loads(next(f))
        if info.get("source", "physical") != "physical":
            raise ValueError("replay cannot establish calibration")
        for line in f:
            yield json.loads(line)["sample"]


def evaluate(path, history):
    with history.open() as f:
        six = {
            r["pose"]: [float(r["a" + k + "_ms2"]) for k in "xyz"]
            for r in csv.DictReader(f)
            if r["pose"] in FACES
        }
    result, correct = fit(six)
    samples = list(readings(path))
    a, g, w, bias = [
        mean([r[key] for r in samples]) for key in ("accel", "gravity", "gyro", "bias")
    ]
    corrected = correct(a)
    tilt = []
    for s in samples:
        w0, x, y, z = s["q"]
        v = [2 * (x * z - w0 * y), 2 * (y * z + w0 * x), 1 - 2 * (x * x + y * y)]
        tilt.append(angle(v, s["gravity"]))
    result.update(
        frames=len(samples),
        mean_accel=a,
        mean_gyro=w,
        mean_bias=bias,
        gyro_residual_norm=math.dist(w, bias),
        mean_force=g,
        raw_norm=math.hypot(*a),
        diagnostic_accel=corrected,
        diagnostic_norm=math.hypot(*corrected),
        angle_to_sflp_deg=angle(corrected, g),
        raw_angle_to_sflp_deg=angle(a, g),
        projection_error_deg=[statistics.fmean(tilt), max(tilt)],
        stationary_std=[
            statistics.pstdev(s["accel"][i] for s in samples) for i in range(3)
        ],
        estimated_hz=[
            ((samples[-1]["imu_seq"][i] - samples[0]["imu_seq"][i]) % 2**32)
            * 1e9
            / (samples[-1]["start_ns"] - samples[0]["start_ns"])
            for i in (0, 1)
        ],
    )
    return result


def windows(directory):
    data = {}
    for face in FACES:
        block = list(readings(directory / (face + ".jsonl")))
        if (
            len(block) < 250
            or max(statistics.pstdev(v["accel"][i] for v in block) for i in range(3))
            > 0.1
        ):
            raise ValueError(f"{face}: need >=250 quiet frames")
        if any(x["seq"] != (y["seq"] + 1) % 2**32 for x, y in zip(block[1:], block)):
            raise ValueError("sample gap")
        data[face] = mean([x["accel"] for x in block])
    return fit(data)[0]


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("input", type=Path)
    cli.add_argument(
        "--history",
        type=Path,
        default=Path(__file__).resolve().parents[2]
        / "docs/measurements/pdb/six-faces.csv",
    )
    a = cli.parse_args()
    print(
        json.dumps(
            windows(a.input) if a.input.is_dir() else evaluate(a.input, a.history),
            indent=2,
        )
    )
