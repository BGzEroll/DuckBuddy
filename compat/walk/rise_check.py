"""Inspect a contiguous, control-thread capture; angles printed in degrees."""

import argparse
import itertools
import json
import lzma
import math
from pathlib import Path

import numpy as np


def read_frames(path):
    op = lzma.open if path.suffix == ".xz" else open
    with op(path, "rt") as f:
        frames = [json.loads(line) for line in f if line.endswith("\n")]
    if not frames or any(
        y["sample"]["seq"] != x["sample"]["seq"] + 1
        for x, y in itertools.pairwise(frames)
    ):
        raise ValueError("empty capture or nonconsecutive frames")
    return frames


def report(frames, phase):
    if phase == "staged":
        for label, group in itertools.groupby(frames, key=lambda x: x["policy"]):
            run = list(group)
            end = run[-1]["details"]
            gx, gy, gz = end["gravity"]
            pitch = math.asin(gx)
            q = end["q"]
            print(
                label,
                len(run),
                "end pitch roll left right (deg)",
                np.round(
                    np.degrees(
                        [
                            pitch,
                            math.atan2(-gy, -gz),
                            pitch + q[2] - q[3] + q[4],
                            pitch - q[12] + q[13] - q[14],
                        ]
                    ),
                    1,
                ),
            )
        return
    start = next(i for i, x in enumerate(frames) if x["policy"] == phase)
    rise = list(itertools.takewhile(lambda x: x["policy"] == phase, frames[start:]))
    print("phase", phase, "frames", len(rise), "previous", start)

    def array(fn):
        return np.array([fn(x) for x in rise])

    gravity = array(lambda x: x["details"]["gravity"])
    gyro = array(lambda x: x["details"]["gyro"])
    pitch = np.degrees(np.arcsin(gravity[:, 0]))
    ms = (array(lambda x: x["start"]) - rise[0]["start"]) / 1e6
    q = array(lambda x: x["details"]["q"])
    sent = array(lambda x: x["output"]["sent"])
    active = [j for j in range(15) if rise[0]["output"]["mask"] & (1 << j)]
    # The verified machine maps all directions to -1 and zero counts to 2048.
    error = np.degrees((2048 - sent) * math.tau / 4096 - q)
    limited = np.degrees(
        array(lambda x: x["output"]["safe"]) - array(lambda x: x["output"]["bounded"])
    )
    print(
        "sample-to-output ms (mean, maximum)",
        np.round(
            [
                np.mean(array(lambda x: x["end"] - x["start"])),
                max(array(lambda x: x["end"] - x["start"])),
            ],
            0,
        )
        / 1e6,
    )
    if phase == "rise" and start and frames[start - 1]["raw"]:
        prev = frames[start - 1 : start + len(rise) - 1]
        obs = array(lambda x: x["details"]["model"]["obs"])
        print(
            "max history mismatch",
            abs(obs[:, 34:48] - np.array([x["raw"] for x in prev])).max(),
        )
        print("neck input at entry (deg)", np.degrees(obs[0, 51]))
    print("ms pitch pitch_rate roll L_hip_error L_knee_error L_ankle_error V_min")
    for i in range(min(len(rise), 26)):
        roll = math.degrees(math.atan2(-gravity[i, 1], -gravity[i, 2]))
        print(
            *np.round(
                [
                    ms[i],
                    pitch[i],
                    np.degrees(gyro[i, 1]),
                    roll,
                    *error[i, 2:5],
                    min(rise[i]["sample"]["voltage"]) / 10,
                ],
                1,
            )
        )
    print("first 500 ms local clips: id count peak_deg")
    ids = [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 15, 16, 17, 18, 19]
    for j in active:
        x = abs(limited[:25, j])
        if x.max() > 1e-5:
            print(ids[j], sum(x > 1e-5), round(x.max(), 2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("trace", type=Path)
    p.add_argument("--phase", default="rise")
    args = p.parse_args()
    report(read_frames(args.trace), args.phase)
