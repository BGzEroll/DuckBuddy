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
    p.add_argument("--stride", type=int, default=0)
    p.add_argument("--cpu", type=int, default=6)
    args = p.parse_args()
    command = [
        "taskset",
        "-c",
        str(args.cpu),
        str(Path.home() / "pdb-direct/bench"),
        "100",
        "4",
        str(args.cycles),
        str(args.stride),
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
