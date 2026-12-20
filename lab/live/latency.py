"""单独测 CPU6 唤醒约束，不动频率和 IRQ 分组以外的设备。"""

import json
import sys
from pathlib import Path

from live.bench import measure
from live.rig import isolate_uart
from suite import D, read

core = Path("/sys/devices/system/cpu/cpu6")
latency = core / "power/pm_qos_resume_latency_us"


def usage():
    return {
        read(p / "name"): int(read(p / "usage"))
        for p in (core / "cpuidle").glob("state*")
    }


for mode in sys.argv[1:]:
    with measure(mode, perf=mode.startswith("perf")) as (launch, wait), isolate_uart():
        saved = read(latency)
        domain = {"big": 6, "small": 0, "mid": 6}.get(mode)
        if domain is not None:
            governor = core.parent / f"cpufreq/policy{domain}/scaling_governor"
            original = read(governor)
            if mode == "mid":
                limit = governor.parent / "scaling_max_freq"
                maximum = read(limit)
                limit.write_text("1404000")
            governor.write_text("performance")
        try:
            if mode.endswith("qos"):
                latency.write_text("1")
            before = usage()
            count = 3000 if mode == "mid" else 1000
            job = launch(
                f"taskset -c 6 chrt -f 50 build/imu 100 {count}", mode + ".imu"
            )
            try:
                wait(job, count / 100 + 4)
            finally:
                state = {k: v - before[k] for k, v in usage().items()}
                state["resume_us"] = read(latency)
                state["exit"] = job.poll()
                (D / (mode + ".idle")).write_text(json.dumps(state) + "\n")
        finally:
            if mode.endswith("qos"):
                latency.write_text(saved)
            if domain is not None:
                governor.write_text(original)
                if mode == "mid":
                    limit.write_text(maximum)
