"""真机并发，只有 PDB INFO/IMU 只读请求，策略输入来自固定仿真集。"""

import json
import struct
import sys
import time
from contextlib import contextmanager
from pathlib import Path

from live.bench import camera, measure
from suite import D, read


@contextmanager
def isolate_uart():
    if (
        Path("/run/duckbuddy-enable-motion").exists()
        or read(Path("/sys/module/pdb_uart/refcnt")) != "0"
    ):
        raise RuntimeError("UART busy or motion permitted")
    for s in ("robotd", "lifed", "padd"):
        if not Path(
            f"/home/orangepi/.config/systemd/user/{s}-dev.service.d/no-motion-lab.conf"
        ).is_file():
            raise RuntimeError("missing motion service interlock")
    irq = next(
        x.split(":")[0].strip()
        for x in Path("/proc/interrupts").read_text().splitlines()
        if x.endswith("pdb-uart7")
    )
    p = Path("/proc/irq") / irq / "smp_affinity_list"
    old = read(p)
    try:
        p.write_text("6")
        yield
    finally:
        p.write_text(old)


def run(peer, tag, seconds, core, fast, policy, sd):
    with (
        measure(tag, fast, fast) as (launch, wait),
        isolate_uart(),
        open("/dev/cpu_dma_latency", "wb", buffering=0) as pm,
    ):
        if fast:
            pm.write(struct.pack("i", 0))
        jobs = {}

        def add(label, cmd, out=None):
            jobs[label] = launch(cmd, out or f"{tag}.{label}")

        if policy:
            wait(
                launch(
                    "taskset -c 7 build/ort build/models/stand.onnx build/models/stand 1 64",
                    "/dev/null",
                ),
                12,
            )
        add("tof", f"taskset -c 3 build/tof 64 15 1 {15 * (seconds + 5)}")
        add(
            "pcm",
            f"taskset -c 4 arecord -D hw:1,0 -r48000 -c2 -fS16_LE --period-size=256 --buffer-size=1024 -d{seconds + 8} -t raw",
            "/dev/null",
        )
        time.sleep(2.6)
        add(
            "frames",
            camera(core, 1920, 1080, 30, 30 * (seconds + 4), 30, "avc+yolo+pipe"),
        )
        time.sleep(0.7)
        add("udp", f"taskset -c 3 python3 udp.py client {peer} {200 * (seconds + 3)}")
        add("imu", f"taskset -c 6 chrt -f 50 build/imu 100 {100 * (seconds + 3)}")
        if sd:
            add("store", "taskset -c 3 build/store read")
        time.sleep(0.5)
        if policy:
            add(
                "rt",
                f"taskset -c 7 build/ort build/models/stand.onnx build/models/stand 1 {seconds * 1000} 1000",
            )
        else:
            add("rt", f"taskset -c 7 build/period 1000 {seconds} 1 1 256")
        pmu = Path("/sys/class/nsi-pmu/hwmon0")
        timer = pmu / "pmu_timer"
        before = read(timer)
        start = time.monotonic()
        with (D / (tag + ".nsi")).open("w") as f:
            print("elapsed", *read(pmu / "available_pmu").split(), sep=",", file=f)
            try:
                while jobs["rt"].poll() is None:
                    launch.check()
                    if time.monotonic() - start > seconds + 5:
                        raise TimeoutError(tag)
                    timer.write_text("100000")
                    time.sleep(0.12)
                    print(
                        round(time.monotonic() - start, 3),
                        *read(pmu / "pmu_bandwidth").split(),
                        sep=",",
                        file=f,
                    )
                    time.sleep(0.38)
            finally:
                timer.write_text(before)
        running = {key: p.poll() is None for key, p in jobs.items() if key != "rt"}
        codes = {}
        for key, p in jobs.items():
            if key == "store":
                continue
            try:
                wait(p, seconds + 8)
            except RuntimeError:
                if p.poll() is None:
                    raise
            codes[key] = p.returncode
        (D / (tag + ".status")).write_text(
            json.dumps({"active_at_rt_end": running, "exit": codes}) + "\n"
        )
        if any(codes.values()) or not all(running.values()):
            raise RuntimeError(tag, running, codes)


if __name__ == "__main__":
    cases = {
        "little": (15, 5, False, False, False),
        "full": (120, 6, True, False, False),
        "policy": (60, 6, True, True, True),
    }
    for name in sys.argv[2:]:
        print(name, flush=True)
        run(sys.argv[1], name, *cases[name])
