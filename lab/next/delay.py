"""一次只改发起 CPU 或 SD 读负载。周期只用乘加，实验不访问 UART。"""

import subprocess as sp
from contextlib import contextmanager
from pathlib import Path

from live.bench import measure


@contextmanager
def observe(tag, cpu):
    policy = Path("/sys/devices/system/cpu/cpufreq/policy6")
    governor = policy / "scaling_governor"
    old = governor.read_text().strip()
    assert old == "schedutil"
    sp.run(["insmod", "build/next/dvfs/duck_freq.ko"], check=True)
    try:
        if cpu:
            governor.write_text("userspace")
        yield
        events = Path("/sys/kernel/debug/duck_transitions").read_bytes()
        Path(f"data/{tag}.events.csv").write_bytes(events)
    finally:
        if cpu:
            governor.write_text(old)
        sp.run(["rmmod", "duck_freq"], check=True)


repeat = False
for cpu, disk in [(0, True), (6, False), (7, False), (7, True), (6, True), (0, True)]:
    tag = f"opp-{cpu}-{'read' if disk else 'idle'}"
    if cpu == 0 and repeat:
        tag += "-repeat"
    repeat = True
    with measure(tag, False) as (launch, wait), observe(tag, cpu):
        load = []
        if disk:
            load.append(launch("build/store read", tag + ".io.txt"))
        if cpu:
            load.append(launch(f"taskset -c {cpu} python3 next/sweep.py"))
        wait(launch("taskset -c 7 build/period 1000 15 1 1 256", tag + ".rt"), 20)
        assert all(p.poll() is None for p in load)
        if cpu:
            load[-1].terminate()
            load[-1].wait()
        print(tag, flush=True)
