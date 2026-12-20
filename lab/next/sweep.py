"""用 userspace 调频器交替请求已有 OPP，控制发起核。由父进程恢复 governor。"""

import time
from pathlib import Path

rate = Path("/sys/devices/system/cpu/cpufreq/policy6/scaling_setspeed")
due = time.monotonic()
for i in range(1000):
    # 刻意使切换时刻相对 1 kHz 任务不断移动。
    rate.write_text("780000" if i % 2 else "2002000")
    due += 0.020137
    time.sleep(max(0, due - time.monotonic()))
