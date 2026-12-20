"""比较 BlueZ LE 发现前后的 UDP 延迟。只计广播事件总数，不与设备连接。"""

import signal
import subprocess as sp
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, nullcontext
from pathlib import Path

from live.bench import measure


def state():
    info = sp.check_output(["bluetoothctl", "show"], text=True)
    assert "Powered: yes" in info
    return "Discovering: yes" in info


@contextmanager
def discovery(tag):
    assert not state()
    assert len(sp.check_output(["hcitool", "con"]).splitlines()) == 1
    monitor = sp.Popen(["stdbuf", "-oL", "btmon"], stdout=sp.PIPE)

    def count_reports():
        return sum(b"Advertising Report (" in line for line in monitor.stdout)

    with ThreadPoolExecutor(1) as pool:
        reports = pool.submit(count_reports)
        scan = sp.Popen(
            ["bluetoothctl", "--timeout", "23", "scan", "le"], stdout=sp.DEVNULL
        )
        try:
            time.sleep(1)
            assert state()
            yield
            assert state()
            assert scan.wait(timeout=5) == 0
        finally:
            if scan.poll() is None:
                scan.terminate()
                scan.wait()
            monitor.send_signal(signal.SIGINT)
            monitor.wait(timeout=5)
            Path(f"data/{tag}.txt").write_text(
                f"reports={reports.result()} rc={scan.returncode}\n"
            )
            assert not state()


for tag in ("radio-control", "radio-discovery", "radio-after"):
    with (
        measure(tag, False) as (launch, wait),
        discovery(tag) if tag == "radio-discovery" else nullcontext(),
    ):
        wait(
            launch(
                f"taskset -c 3 python3 next/traffic.py client {sys.argv[1]} 20",
                tag + ".net.csv",
            ),
            25,
        )
        print(tag, flush=True)
