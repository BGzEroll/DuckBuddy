"""Read-only IPC probe and service telemetry. No direct UART access."""

import json
import os
import socket
import time
from pathlib import Path


def rpc(method, params=None, path="/tmp/robotd.sock"):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(3)
        s.connect(str(path))
        s.sendall(
            json.dumps(
                dict(jsonrpc="2.0", id=1, method=method, params=params or {})
            ).encode()
            + b"\n"
        )
        stream = s.makefile()
        response = json.loads(stream.readline())
        if "error" in response:
            raise RuntimeError(response["error"])
        if method == "robot.subscribe":
            return json.loads(stream.readline())["params"]
        return response["result"]


def monitor():
    with socket.socket(socket.AF_UNIX) as s:
        s.connect("/tmp/robotd.sock")
        import struct

        pid, _, _ = struct.unpack(
            "3i", s.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
        )
    folder = Path("/proc") / str(pid)
    while folder.exists():
        try:
            status = rpc("gateway.status")
            h = rpc("robot.health")
            data = (folder / "stat").read_text().split()
            t = max(
                int(p.read_text())
                for p in Path("/sys/class/thermal").glob("thermal_zone*/temp")
            )
            print(
                json.dumps(
                    dict(
                        t=time.monotonic(),
                        cpu=(int(data[13]) + int(data[14])) / os.sysconf("SC_CLK_TCK"),
                        rss_kib=int(data[23]) * os.sysconf("SC_PAGE_SIZE") // 1024,
                        temp_mC=t,
                        age_us=status["age_us"],
                        blocked=status["writes_blocked"],
                        loop=h.get("control_loop"),
                        imu=h.get("imu"),
                        healthy=h["healthy"],
                    )
                ),
                flush=True,
            )
        except (OSError, ValueError):
            break
        time.sleep(2)


if __name__ == "__main__":
    monitor()
