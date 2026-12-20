"""配合 duration.sh，按温度只下调已列出的 OPP，不改变负载或原有停机线。"""

import signal
import subprocess as sp
import sys
import time
from pathlib import Path


def stop(sig, frame):
    raise SystemExit(128 + sig)


signal.signal(signal.SIGTERM, stop)
tag = sys.argv[1]
base = Path("/sys/devices/system/cpu/cpufreq")
limits = [base / f"policy{i}/scaling_max_freq" for i in (0, 6)]
original = [p.read_text().strip() for p in limits]
sensors = list(Path("/sys/class/thermal").glob("thermal_zone*/temp"))
levels = [(78000, 1404000, 1716000), (80000, 1196000, 1404000)]
levels.append((79000, 1014000, 1196000))
try:
    while (
        sp.run(
            ["systemctl", "is-active", "--quiet", f"duck-research-{tag}.service"],
            check=False,
        ).returncode
        == 0
    ):
        peak = max(int(t.read_text()) for t in sensors)
        if levels and peak >= levels[0][0]:
            _, little, big = levels.pop(0)
            for p, v in zip(limits, [little, big]):
                p.write_text(str(v))
            print(time.monotonic_ns(), peak, little, big, flush=True)
        time.sleep(1)
finally:
    for p, v in zip(limits, original):
        p.write_text(v)
    print(time.monotonic_ns(), "restore", *original, flush=True)
