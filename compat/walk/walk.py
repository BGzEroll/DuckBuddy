#!/usr/bin/env python3
"""Local r16 controller. No startup torque, raw frame API or automatic restart."""

import argparse
import json
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

root = Path(__file__).resolve().parent
sock = root / "control.sock"
stop_file = root / "stop"
profile = root / "current"


def rpc(method, **params):
    with socket.socket(socket.AF_UNIX) as client:
        client.settimeout(0.5)
        client.connect(str(sock))
        req = {"jsonrpc": "2.0", "id": 1, "method": method, "params": params}
        client.sendall(json.dumps(req).encode() + b"\n")
        res = json.loads(client.makefile().readline())
    if "error" in res:
        raise RuntimeError(res["error"])
    return res["result"]


def run(mode, record, six_face=False):
    subprocess.run(
        ["sha256sum", "-c", "--quiet", "models.sha256"], cwd=root, check=True
    )
    os.environ["ORT_DYLIB_PATH"] = str(
        Path.home() / "robot/onnxruntime-linux-aarch64-1.28.3/lib/libonnxruntime.so"
    )
    args = [
        "taskset",
        "-c",
        "6",
        "./robotd",
        "--socket",
        sock,
        "--params",
        profile / "robotd.toml",
    ]
    if mode in ("shadow", "read"):
        args.append("--read-only")
        if mode == "shadow":
            args.append("--shadow")
    else:
        args.extend(["--motion", mode])
    if six_face:
        args.append("--six-face")
    if record:
        args.extend(["--record", record.resolve()])
    child = subprocess.Popen(args, cwd=root)
    try:
        # Let ORT and the battery check finish before watching live ticks.
        start = time.monotonic()
        while child.poll() is None:
            time.sleep(0.15)
            if time.monotonic() - start < 4 or child.poll() is not None:
                continue
            if rpc("gateway.status")["feedback_age_ms"] > 300:
                raise RuntimeError("controller stopped updating")
    except KeyboardInterrupt:
        pass
    finally:
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(1)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        if child.returncode < 0 and mode in ("bench", "balance", "steps"):
            # A new owner may only open after an unambiguous handover.
            result = subprocess.run([root / "bench", "relax"], check=False)
            if result.returncode:
                raise RuntimeError("卸力未确认，立即支撑并切断舵机电源")
        if child.returncode and mode == "ground":
            print("地面控制已退出，舵机可能保持目标。立即支撑后断电。", flush=True)
    return child.returncode


def move(vx, vyaw, seconds):
    if not (abs(vx) <= 0.12 and abs(vyaw) <= 0.3 and 0 < seconds <= 3):
        raise ValueError("测试范围为 ±0.12 m/s、±0.3 rad/s、最多 3 秒")
    stop_file.touch()
    mark = stop_file.stat().st_mtime_ns
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end and stop_file.stat().st_mtime_ns == mark:
            rpc("robot.move", vx=vx, vy=0.0, vyaw=vyaw)
            time.sleep(0.04)
    finally:
        rpc("robot.stop")


def main():
    parser = argparse.ArgumentParser()
    cmd = parser.add_subparsers(dest="action", required=True)
    start = cmd.add_parser("run")
    start.add_argument("mode", choices=("read", "shadow", "bench", "balance", "steps", "ground"))
    start.add_argument("--record", type=Path)
    start.add_argument("--six-face", action="store_true", help="仅当前 PDB 临时补正，限 read/shadow/balance/steps")
    go = cmd.add_parser("move")
    go.add_argument("vx", type=float)
    go.add_argument("seconds", type=float)
    go.add_argument("--yaw", type=float, default=0.0)
    for name in ("hold", "init", "steps", "enable", "disable", "stop", "relax", "status"):
        cmd.add_parser(name)
    args = parser.parse_args()
    if args.action == "run":

        def stop(*_):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGHUP, stop)
        return run(args.mode, args.record, args.six_face)
    if args.action == "move":
        return move(args.vx, args.yaw, args.seconds)
    if args.action == "status":
        state = rpc("gateway.status")
        print(
            json.dumps(
                {
                    k: state[k]
                    for k in (
                        "backend",
                        "shadow",
                        "feedback_age_ms",
                        "motion_allowed",
                        "powered",
                        "balance",
                        "steps",
                        "six_face",
                    )
                }
            )
        )
        print(json.dumps(rpc("robot.health")))
        return
    if args.action in ("stop", "disable", "relax"):
        stop_file.touch()
    if args.action in ("hold", "steps"):
        reply = rpc("gateway." + args.action)
    elif args.action in ("enable", "disable"):
        reply = rpc("robot.enable", on=args.action == "enable")
    else:
        reply = rpc("robot." + args.action)
    print(reply)
    return int(not reply["accepted"])


if __name__ == "__main__":
    raise SystemExit(main())
