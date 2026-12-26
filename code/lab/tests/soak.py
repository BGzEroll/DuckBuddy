"""Board-only read-only joint bench. IPC telemetry and concurrent local camera load."""

import json
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "r16-ro"))
from status import rpc


def system(*args):
    return subprocess.run(
        ["systemctl", "--user", *args, "duck-r16-ro"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def profile(pid):
    stat = Path(f"/proc/{pid}/stat").read_text().split()
    irq = [
        x.split()
        for x in Path("/proc/interrupts").read_text().splitlines()
        if "4601000.dma" in x or "pdb-uart7" in x
    ]
    freq = sorted(
        Path("/sys/devices/system/cpu/cpufreq").glob("policy*/scaling_cur_freq")
    )
    return {
        "t": time.monotonic(),
        "idle": [
            int(state.read_text())
            for state in sorted(
                Path("/sys/devices/system/cpu/cpu6/cpuidle").glob("state*/time")
            )
        ],
        "audio": Path("/proc/asound/card1/pcm0c/sub0/status")
        .read_text()
        .startswith("state: RUNNING"),
        "cpu": (int(stat[13]) + int(stat[14])) / os.sysconf("SC_CLK_TCK"),
        "irq": sum(sum(map(int, x[1:9])) for x in irq),
        "khz": [int(x.read_text()) for x in freq],
        "temp": max(
            int(x.read_text())
            for x in Path("/sys/class/thermal").glob("thermal_zone*/temp")
        ),
    }


def main():
    camera = None
    duration = int(sys.argv[1]) if len(sys.argv) > 1 else 1801
    system("start")
    try:
        time.sleep(3)
        pid = int(system("show", "-p", "MainPID", "--value"))
        start = time.monotonic()
        previous = 0
        while True:
            status = rpc("gateway.status")
            health = rpc("robot.health")
            frame = status["frame"]
            s = frame["sample"]
            if (
                status["motion_allowed"]
                or not s["direct"]
                or s["written"]
                or s["seq"] <= previous
                or min(s["voltage"]) < 66
            ):
                raise RuntimeError("observation stopped or voltage low")
            previous = s["seq"]
            row = profile(pid)
            row.update(
                age=status["age_us"],
                seq=previous,
                tick=s["tick"],
                health=health["healthy"],
                loop=health.get("control_loop"),
                voltage=min(s["voltage"]),
                camera=camera is not None,
            )
            print(json.dumps(row), flush=True)
            if previous >= duration * 50 and row["t"] - start >= duration:
                break
            if row["t"] - start > min(duration / 4, 60) and not camera:
                camera = subprocess.Popen(
                    [Path.home() / "visiond/duckcam", "--nv12"],
                    stdout=subprocess.DEVNULL,
                )
            if camera and camera.poll() is not None:
                raise RuntimeError("camera stopped")
            time.sleep(2)
    finally:
        system("stop")
        if camera:
            camera.terminate()
            camera.wait(timeout=8)


if __name__ == "__main__":
    main()
