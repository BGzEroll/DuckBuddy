"""Launch full ARM64 robotd on an isolated socket with FakeIo only."""

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from status import rpc


def main():
    root = Path(sys.argv[1]).resolve()
    argv = sys.argv[2:]
    with tempfile.TemporaryDirectory() as tmp:
        sock = Path(tmp) / "fake.sock"

        def ask(method, params=None):
            return rpc(method, params, sock)

        labels = set()

        def observe(seconds, walk=False):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if walk:
                    ask("robot.move", dict(vx=0.15, vy=0.0, vyaw=0.0))
                frame = ask("robot.subscribe")
                assert len(frame["joints"]) == 15
                labels.add(frame["policy"])
                time.sleep(0.08)

        p = subprocess.Popen(
            [
                *argv,
                "--fake",
                "--params",
                str(root / "current/robotd.toml"),
                "--socket",
                str(sock),
            ],
            cwd=root,
        )
        try:
            for _ in range(200):
                assert p.poll() is None
                if (
                    sock.exists()
                    and ask("robot.health").get("control_loop", {}).get("ticks", 0)
                    > 160
                ):
                    break
                time.sleep(0.1)
            h = ask("robot.health")
            assert h["imu"]["ready"]
            for method, params, seconds in [
                ("robot.init", {}, 2.6),
                ("robot.enable", {"on": True}, 0.6),
                ("walk", {}, 1.2),
                ("robot.do", {"skill": "sit_toggle"}, 1.0),
                ("robot.do", {"skill": "sit_toggle"}, 1.4),
                ("robot.do", {"skill": "ground_pick"}, 3.3),
                ("robot.do", {"skill": "roulade"}, 3.5),
                ("robot.enable", {"on": False}, 0.6),
                ("robot.relax", {}, 0.4),
            ]:
                if method != "walk":
                    result = ask(method, params)
                    assert result["accepted"], (method, result)
                observe(seconds, method == "walk")
            assert {
                "homing",
                "stand",
                "walk",
                "sit",
                "rise",
                "ground_pick",
                "roulade",
            } <= labels, labels
            print(
                json.dumps(
                    dict(
                        backend="FakeIo",
                        platform="qemu-aarch64"
                        if "qemu-aarch64" in argv
                        else os.uname().machine,
                        policies=sorted(labels),
                        relax=True,
                        health=h,
                    ),
                    indent=2,
                )
            )
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
            assert p.wait(timeout=10) == 0


if __name__ == "__main__":
    main()
