"""板端运行，使用单调时钟打点。只将生成的测试包发给开发机。"""

import json
import signal
import struct
import sys
import time
from contextlib import contextmanager
from pathlib import Path

from live.bench import IRQS, camera
from suite import irq_counts, monitor, read, settings, zones


@contextmanager
def placement(tuned):
    saved = {}

    def change(path, value):
        saved[path] = read(path)
        path.write_text(value)

    try:
        for line in Path("/proc/interrupts").read_text().splitlines():
            fields = line.split()
            if not fields:
                continue
            irq = fields[0].rstrip(":")
            name = fields[-1]
            if name == "pdb-uart7":
                change(Path("/proc/irq") / irq / "smp_affinity_list", "4")
            if tuned and name in ["5900000.isp", "5832000.vinc", "mmc1"]:
                change(Path("/proc/irq") / irq / "smp_affinity_list", "1")
        if tuned:
            change(Path("/sys/devices/virtual/workqueue/cpumask"), "3f")
        if tuned == 2:
            base = Path("/sys/devices/system/cpu/cpufreq")
            change(base / "policy0/scaling_max_freq", "1014000")
            change(base / "policy6/scaling_max_freq", "1196000")
        yield
    finally:
        for path, value in reversed(saved.items()):
            path.write_text(value)


def run(tag, seconds, core, codec, algo, tuned, peer):
    # 频率域为默认或 performance。测试结束后自动还原。
    while max(int(read(p / "temp")) for p in zones) > 65000:
        time.sleep(2)
    d = Path("next/data") / tag
    d.mkdir()
    with (
        settings(tuned, tuned),
        placement(tuned),
        monitor(tag, observe_retune=True) as (start, wait),
        open("/dev/cpu_dma_latency", "wb", buffering=0) as pm,
    ):
        if tuned:
            pm.write(struct.pack("i", 0))
        jobs = {}

        def launch(label, cmd):
            jobs[label] = start(
                cmd,
                "/dev/null" if label in ("mic", "speaker") else "../" + str(d / label),
            )

        wait(
            start(
                "taskset -c 7 build/ort build/models/stand.onnx build/models/stand 1 64",
                "/dev/null",
            ),
            10,
        )
        irq0 = irq_counts()
        # 传感器自由运行实测约 15.08 Hz，按上界留出启动、结果写盘余量。
        tof_count = (seconds * 153 + 9) // 10 + 150
        launch("tof", f"taskset -c 3 build/tof 64 15 1 {tof_count}")
        audio = f"-D hw:1,0 -r48000 -fS16_LE -c2 -t raw --period-size=512 --buffer-size=4096 -d{seconds + 12}"
        launch("mic", f"taskset -c 4 arecord {audio}")
        launch("speaker", f"taskset -c 4 aplay {audio} /dev/zero")
        for _ in range(6):
            time.sleep(0.45)
            start.check()
        launch(
            "frames",
            camera(
                core,
                1920,
                1080,
                30,
                (seconds + 6) * 30,
                30,
                codec + "+yolo+pipe" + algo,
            ),
        )
        time.sleep(0.7)
        launch(
            "net", f"taskset -c 3 python3 next/traffic.py client {peer} {seconds + 7}"
        )
        launch("sd", f"taskset -c 3 python3 next/card.py {seconds + 7}")
        launch("uart", f"taskset -c 6 chrt -f 50 next/serial 100 {100 * (seconds + 6)}")
        time.sleep(0.8)
        for name, p in jobs.items():
            if p.poll() is not None:
                raise RuntimeError(name, p.returncode)
        (d / "dma.txt").write_text(read(Path("/sys/kernel/debug/dmaengine/summary")))
        (d / "affinity.txt").write_text(
            "\n".join(
                f"{l.split()[-1]} {read(Path('/proc/irq') / l.split(':')[0].strip() / 'effective_affinity_list')}"
                for l in Path("/proc/interrupts").read_text().splitlines()
                if l.split()
                and l.split()[-1] in IRQS | {"mmc1", "4601000.dma-controller"}
            )
        )
        pmu = Path("/sys/class/nsi-pmu/hwmon0")
        timer = pmu / "pmu_timer"
        old = read(timer)
        launch(
            "period",
            f"taskset -c 7 build/ort build/models/stand.onnx build/models/stand 1 {seconds * 1000} 1000",
        )
        t0 = time.monotonic()
        early = {}
        try:
            with (d / "nsi").open("w", buffering=1) as f:
                print("elapsed", *read(pmu / "available_pmu").split(), sep=",", file=f)
                while jobs["period"].poll() is None:
                    start.check()
                    dt = time.monotonic() - t0
                    if dt > seconds + 20:
                        raise TimeoutError("ORT")
                    for name, p in jobs.items():
                        if name != "period" and p.poll() is not None:
                            if p.returncode:
                                raise RuntimeError(name, p.returncode, dt)
                            early.setdefault(name, dt)
                    timer.write_text("100000")
                    time.sleep(0.12)
                    print(
                        round(dt, 3),
                        *read(pmu / "pmu_bandwidth").split(),
                        sep=",",
                        file=f,
                    )
                    time.sleep(0.38)
        finally:
            timer.write_text(old)
        elapsed = time.monotonic() - t0
        for name, p in jobs.items():
            wait(p, seconds * 0.15 + 30)
        delta = {
            k: v - irq0[k]
            for k, v in irq_counts().items()
            if k in IRQS | {"mmc1", "mmc2", "4601000.dma-controller"}
        }
        (d / "done.json").write_text(
            json.dumps(
                {
                    "seconds": seconds,
                    "elapsed": elapsed,
                    "early": early,
                    "tof_count": tof_count,
                    "core": core,
                    "mode": codec + algo,
                    "tuned": tuned,
                    "irq": delta,
                    "rc": {k: p.returncode for k, p in jobs.items()},
                }
            )
            + "\n"
        )

        if early:
            raise RuntimeError("finished before policy flush", early)


if __name__ == "__main__":

    def stop(sig, frame):
        raise SystemExit(128 + sig)

    signal.signal(signal.SIGTERM, stop)
    tag, duration, core, codec, algo, tuned, peer = sys.argv[1:]
    run(
        tag,
        int(duration),
        int(core),
        codec,
        {"vk": "+vk", "neon": ""}[algo],
        int(tuned),
        peer,
    )
