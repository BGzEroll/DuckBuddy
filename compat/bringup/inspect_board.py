"""Run on the Orange Pi. Motion rejection tests only run with a replay daemon."""

import json
import socket
import subprocess
import time
import urllib.request
from pathlib import Path

from status import rpc


def inspect():
    s = rpc("gateway.status")
    mode = s["backend"]
    h = rpc("robot.health")
    frame = rpc("robot.subscribe", {"hz": 20})
    state = {k: frame[k] for k in ("policy", "safety", "loop")}
    out = dict(
        backend=mode,
        health=h,
        state=state,
        devices=len(frame["joints"]),
        boot_checked=s["startup"]["torque_checked_off"],
    )
    out["services"] = {
        unit: subprocess.run(
            ["systemctl", "--user", "is-active", unit], capture_output=True, text=True
        ).stdout.strip()
        for unit in (
            "duck-ro-lifed",
            "duck-ro-padd",
            "duck-ro-voiced",
            "duck-ro-visiond",
            "duck-ro-tofd",
            "duckweb-dev",
        )
    }
    out["sockets"] = {
        p: Path("/tmp", p).is_socket()
        for p in (
            "padd/tap.sock",
            "tofd.sock",
            "lifed.sock",
            "visiond.sock",
            "robotd.sock",
        )
    }
    with urllib.request.urlopen("http://127.0.0.1:8088/api/console", timeout=12) as r:
        data = json.load(r)
        out["console"] = {
            "backend": data.get("backend"),
            "ready": data["ready"],
            "models": [m["file"] for m in data["models"] if m["state"] == "loaded"],
            "servos": len(data["servos"]),
        }
    if mode == "recording-replay":
        refused = []
        for method in (
            "robot.enable",
            "robot.init",
            "robot.move",
            "robot.relax",
            "robot.mouth",
            "robot.head",
            "robot.do",
            "robot.pose",
            "robot.shutdown",
            "robot.setMode",
            "robot.sound",
            "robot.rest",
        ):
            try:
                rpc(method, {"on": True})
            except RuntimeError as e:
                assert "read-only" in str(e)
                refused.append(method)
            else:
                raise AssertionError(method)
        with socket.socket(socket.AF_UNIX) as sock:
            sock.connect("/tmp/robotd.sock")
            sock.sendall(
                b'{"jsonrpc":"2.0","method":"robot.move","params":{"vx":0.1,"vy":0,"vyaw":0}}\n'
            )
        rpc("shadow.command", dict(twist=[0.12, 0, 0]))
        time.sleep(0.12)
        after = rpc("gateway.status")
        assert after["writes_blocked"] >= s["writes_blocked"] + len(refused) + 1
        virtual = after["frame"]["shadow"]
        assert (
            virtual["policy"] == "walk"
            and len(virtual["action"]) == 14
            and virtual["obs"][48] > 0.1
        )
        assert not after["frame"]["sample"]["written"]
        out.update(
            refused=refused,
            notification_blocked=True,
            shadow=virtual,
            uart_opens=int(Path("/sys/module/pdb_uart/refcnt").read_text()),
        )
    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    inspect()
