import contextlib
import struct
import sys
import time

from suite import D, changes, irq_counts, monitor, period, read, settings, zones


def mixed(tag, fast, core, seconds, compute):
    while max(int(read(z / "temp")) for z in zones) > 59000:
        time.sleep(2)
    with (
        settings(fast, fast),
        monitor(tag) as run,
        open("/dev/cpu_dma_latency", "wb", buffering=0)
        if fast
        else contextlib.nullcontext() as pm,
    ):
        if fast:
            pm.write(struct.pack("i", 0))
        launch, wait = run
        before = irq_counts()
        jobs = {}

        def add(name, cmd):
            jobs[name] = launch(
                cmd, "/dev/null" if name == "pcm" else tag + "-" + name + ".txt"
            )

        add("tof", f"taskset -c 3 build/tof 64 15 1 {15 * (seconds + 4)}")
        add(
            "pcm",
            f"taskset -c 4 arecord -D hw:1,0 -r48000 -c2 -fS16_LE --period-size=256 --buffer-size=1024 -d{seconds + 7} -t raw",
        )
        time.sleep(2.6)
        drain = " 0.15" if tag == "sustain" else ""
        add(
            "video",
            f"taskset -c 0-5 python3 video.py avc 1280 720 30 {30 * (seconds + 3)} 0{drain}",
        )
        add(
            "yolo",
            f"taskset -c 5 build/vip /opt/yolov5/model/yolov5.nb - 1 -{seconds + 3}",
        )
        if compute:
            add("gpu", f"taskset -c 1 build/gpu -{seconds + 3}")
            add("cnn", f"taskset -c 4 build/g2d -{seconds + 3}")
        add(
            "udp",
            f"taskset -c 3 python3 udp.py client {sys.argv[1]} {200 * (seconds + 2)}",
        )
        time.sleep(0.8)
        if tag == "sustain":
            launch("taskset -c 6 build/bench", tag + "-memory.txt")
        period(run, tag, core, 1000, seconds)
        running = {k: v.poll() is None for k, v in jobs.items()}
        with open(D / (tag + "-status.txt"), "w") as f:
            for name, p in jobs.items():
                active = running[name]
                try:
                    wait(p, seconds + 8)
                except RuntimeError:
                    if p.poll() is None:
                        raise
                print(name, active, p.returncode, file=f, flush=True)
            print(changes(before), file=f)


for tag, fast, core, duration, compute in [
    ("mixbase", False, 7, 15, False),
    ("mixirq", True, 7, 15, False),
    ("mixlittle", True, 4, 15, False),
    ("mixfull", True, 7, 30, True),
    ("sustain", True, 7, 120, True),
]:
    if len(sys.argv) == 2 or tag in sys.argv[2:]:
        mixed(tag, fast, core, duration, compute)
