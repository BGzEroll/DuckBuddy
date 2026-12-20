"""同一张卡，固定直接读负载，分类记录 CPU7 周期和读盘时间。"""

import struct
import sys
from contextlib import nullcontext

from live.bench import measure
from next.runner import placement

for case in sys.argv[1:]:
    tag = "disk-" + case
    tuned = case == "isolated"
    with (
        measure(tag, case in ("performance", "isolated"), tuned) as (launch, wait),
        placement(tuned),
        open("/dev/cpu_dma_latency", "wb", buffering=0)
        if tuned
        else nullcontext() as qos,
    ):
        if tuned:
            qos.write(struct.pack("i", 0))
        core = "3" if tuned else "0-7"
        if case != "idle":
            read = launch(f"taskset -c {core} build/store read", tag + ".io.txt")
        wait(launch("taskset -c 7 build/period 1000 15 1 1 256", tag + ".rt"), 20)
        if case != "idle":
            assert read.poll() is None
        print(case, "done", flush=True)
