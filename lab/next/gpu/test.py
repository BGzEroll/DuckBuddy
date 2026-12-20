"""跨接口等价计算和缓冲区校验。保留每个 API 的独立退出码。"""

import sys
from pathlib import Path

from live.bench import measure


def execute(tag, cmd, seconds):
    with measure(tag) as (launch, wait):
        p = launch(cmd, tag + ".result")
        try:
            wait(p, seconds)
        except RuntimeError:
            if p.poll() is None:
                raise
        Path("data", tag + ".code").write_text(str(p.returncode) + "\n")
        print(tag, p.returncode, flush=True)


if __name__ == "__main__":
    if "memory" in sys.argv:
        for mode in ["prime", "arm", "armhost", "khr", "rgb", "nv12", "nv21", "eglcl"]:
            for heap in ["system", "reserved"]:
                execute("dma-" + mode + "-" + heap, f"next/interop {mode} {heap}", 8)
        for heap in ["system", "reserved"]:
            execute(
                "display-" + heap,
                f"env DRM=/dev/dri/card0 next/interop prime {heap}",
                8,
            )
        for heap in ["host", "system", "reserved", "export"]:
            execute("vk-" + heap, f"next/vkcheck {heap}", 8)
    if "compute" in sys.argv:
        for core, api in [(6, "vk"), (6, "es"), (6, "cl"), (6, "cpu"), (5, "cpu")]:
            execute(f"bench-{api}{core}", f"taskset -c {core} next/bench {api}", 95)
    if "parallel" in sys.argv:
        with measure("parallel") as (launch, wait):
            jobs = [
                launch(
                    f"taskset -c {core} next/bench {api} f4", f"parallel-{api}.result"
                )
                for core, api in [(5, "cl"), (6, "vk")]
            ]
            for p in jobs:
                wait(p, 45)
