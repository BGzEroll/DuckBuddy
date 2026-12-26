"""Run a finite 100 Hz bench. Store every cycle and record resource usage separately."""

import argparse
import json
import subprocess
import time
from pathlib import Path

from soak import profile


def main():
    p = argparse.ArgumentParser()
    p.add_argument("prefix")
    p.add_argument("cycles", type=int)
    p.add_argument("--slow", type=int, default=0)
    p.add_argument("--hz", type=int, default=100)
    p.add_argument("--width", type=int, default=4)
    p.add_argument("--group", type=int, default=15)
    p.add_argument("--imu-first", action="store_true")
    p.add_argument("--cpu", type=int, default=6)
    args = p.parse_args()
    command = [
        "taskset",
        "-c",
        str(args.cpu),
        str(Path(__file__).resolve().parent / "bench"),
        str(args.cycles),
        str(args.hz),
        str(args.width),
        str(args.slow),
        str(args.group),
        str(int(args.imu_first)),
    ]
    with (
        open(args.prefix + ".csv", "x") as data,
        open(args.prefix + ".log", "x") as log,
        open(args.prefix + ".jsonl", "x") as monitor,
    ):
        child = subprocess.Popen(command, stdout=data, stderr=log)
        while child.poll() is None:
            try:
                print(json.dumps(profile(child.pid)), file=monitor, flush=True)
            except FileNotFoundError:
                break
            time.sleep(1)
        raise SystemExit(child.wait())


if __name__ == "__main__":
    main()
