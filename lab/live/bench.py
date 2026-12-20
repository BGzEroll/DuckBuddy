"""同一板卡对比。只归档数值，ISP 提示单独记录。"""

import json
import time
from contextlib import contextmanager

from suite import D, irq_counts, monitor, read, settings, zones

IRQS = {
    "5900000.isp",
    "5832000.vinc",
    "cedar_dev_ve2",
    "vipcore_0",
    "5440000.g2d",
    "pvrsrvkm",
    "2512000.twi",
    "pdb-uart7",
}


def camera(tag, core, w, h, fps, n, lock, mode, fmt="nv12"):
    return f"taskset -c {core} build/vin 8 {w} {h} {fps} {n} {lock} {fmt} {mode}"


@contextmanager
def measure(tag, perf=True, move=False):
    while max(int(read(z / "temp")) for z in zones) > 64000:
        time.sleep(2)
    with settings(perf, move), monitor(tag) as run:
        before = irq_counts()
        try:
            yield run
        finally:
            delta = {
                k: v - before.get(k, 0) for k, v in irq_counts().items() if k in IRQS
            }
            (D / (tag + ".irq")).write_text(json.dumps(delta) + "\n")


def sweep():
    # 视频请求、ISP 最低帧率、传统逐帧同步、跨帧重叠、显式 GPU 传输。
    cases = [
        ("auto", 1920, 1080, 30, 55, 0, "raw"),
        ("rate15", 1280, 720, 15, 66, 15, "raw"),
        ("rate60", 1280, 720, 60, 90, 60, "raw"),
        ("vga", 640, 480, 30, 90, 30, "raw", "nv21"),
        ("maxsize", 3280, 2464, 30, 90, 30, "raw"),
        ("hd", 1920, 1080, 30, 180, 30, "raw"),
        ("enc", 1920, 1080, 30, 180, 30, "avc"),
        ("npu", 1920, 1080, 30, 180, 30, "yolo+pipe"),
        ("serial", 1920, 1080, 30, 180, 30, "avc+yolo"),
        ("gpu", 1280, 720, 30, 140, 30, "avc+yolo+pipe+cl"),
        ("pipe720", 1280, 720, 30, 240, 30, "avc+yolo+pipe"),
        ("pipe1080", 1920, 1080, 30, 240, 30, "avc+yolo+pipe"),
    ]
    for tag, *args in cases:
        print(tag, flush=True)
        with measure(tag) as (launch, wait):
            wait(launch(camera(tag, 6, *args), tag + ".frames"), 18)


if __name__ == "__main__":
    sweep()
