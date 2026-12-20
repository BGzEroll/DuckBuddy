"""NSI PMU 每次闩锁 100 ms，结果为读写合计 KiB。"""

import time

from suite import D, Path, monitor, read, settings

pmu = Path("/sys/class/nsi-pmu/hwmon0")
timer = pmu / "pmu_timer"
old = read(timer)
cmds = {
    "gpu": "build/gpu -6",
    "cnn": "build/g2d -6",
    "video": "python3 video.py avc 1920 1080 30 180 0 0.15",
    "yolo": "build/vip /opt/yolov5/model/yolov5.nb - 1 -6",
}
with settings(True), open(D / "bandwidth.csv", "w") as f:
    print("scenario,elapsed", *read(pmu / "available_pmu").split(), file=f, sep=",")
    try:
        for tag in ["idle", *cmds, "all"]:
            with monitor("nsi" + tag) as (launch, wait):
                jobs = [
                    launch(cmd, "nsi-" + tag + "-" + k + ".txt")
                    for k, cmd in cmds.items()
                    if tag in (k, "all")
                ]
                start = time.monotonic()
                for i in range(22):
                    timer.write_text("100000")
                    time.sleep(0.115)
                    print(
                        tag,
                        round(time.monotonic() - start, 3),
                        *read(pmu / "pmu_bandwidth").split(),
                        file=f,
                        sep=",",
                        flush=True,
                    )
                    launch.check()
                for p in jobs:
                    wait(p, 9)
    finally:
        timer.write_text(old)
