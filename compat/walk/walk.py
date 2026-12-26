#!/usr/bin/env python3
"""Local r16 controller. No startup torque, raw frame API or automatic restart."""

import argparse
import contextlib
import fcntl
import json
import math
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

root = Path(__file__).resolve().parent
sock = root / "control.sock"
stop_file = Path("/dev/shm") / f"duck-stop-{os.getuid()}"
profile = root / "current"


def rpc(method, **params):
    with socket.socket(socket.AF_UNIX) as client:
        client.settimeout(0.5)
        client.connect(str(sock))
        req = {"jsonrpc": "2.0", "id": 1, "method": method, "params": params}
        client.sendall(json.dumps(req).encode() + b"\n")
        stream = client.makefile()
        res = json.loads(stream.readline())
        if "error" not in res and method == "robot.subscribe":
            return json.loads(stream.readline())["params"]
    if "error" in res:
        raise RuntimeError(res["error"])
    return res["result"]


# The actuator trim is a policy input in degrees, not a position command.
LANDING_NECK = -65.0
SEATED_NECK = -24.0


def folding(pitch, joints):
    return pitch <= -7 or joints[3] - joints[13] >= math.radians(20)


def folded(pitch, joints):
    return pitch > -10 and joints[3] - joints[13] >= math.radians(120)


def require_ram(folder):
    filesystem = subprocess.check_output(
        ["findmnt", "-n", "-o", "FSTYPE", "-T", folder.resolve()], text=True
    ).strip()
    if filesystem != "tmpfs":
        raise RuntimeError(f"{folder} 不在内存盘，请使用 RAM 工作目录或通过 SSH 输出")


def run(mode, record, six_face=None):
    require_ram(root)
    if record:
        require_ram(record.resolve().parent)
    if six_face is None:
        six_face = json.loads((profile / "profile.json").read_text()).get(
            "six_face", False
        )
    subprocess.run(
        ["sha256sum", "-c", "--quiet", "models.sha256"], cwd=root, check=True
    )
    os.environ["ORT_DYLIB_PATH"] = str(
        Path.home() / "robot/onnxruntime-linux-aarch64-1.28.3/lib/libonnxruntime.so"
    )
    with (root / "robotd").open("rb") as f:
        if f.read(4) != b"\x7fELF":
            raise RuntimeError("robotd 文件头损坏，需重新部署")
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
        if child.returncode < 0 and mode == "bench":
            # A new owner may only open after an unambiguous handover.
            result = subprocess.run([root / "bench", "relax"], check=False)
            if result.returncode:
                raise RuntimeError("卸力未确认，立即支撑并切断舵机电源")
        if child.returncode and mode == "ground":
            print("地面控制已退出，舵机可能保持目标。立即支撑后断电。", flush=True)
    return child.returncode


def claim():
    lease = (Path("/dev/shm") / f"duck-motion-{os.getuid()}.lock").open("a")
    try:
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lease.close()
        raise RuntimeError("已有控制任务，先执行 stop")
    return lease


@contextlib.contextmanager
def command_lock():
    with stop_file.open("a+") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield f


def stop():
    # A human stop invalidates the current task before issuing the IPC stop.
    with command_lock() as f:
        f.truncate(0)
        f.write(str(time.monotonic_ns()))
        f.flush()
        return rpc("robot.stop")


def stamp():
    return stop_file.read_bytes() if stop_file.exists() else b""


def twist(mark, vx, vy, yaw):
    with command_lock():
        if stamp() != mark:
            return False
        return rpc("robot.move", vx=vx, vy=vy, vyaw=yaw)["accepted"]


def move(vx, vyaw, seconds, vy=0.0, observe=None):
    if not all(map(math.isfinite, (vx, vy, vyaw, seconds))) or seconds <= 0:
        raise ValueError("速度和时间须是有限值，时间须为正")
    with claim():
        with command_lock():
            mark = stamp()
        end = time.monotonic() + seconds
        try:
            while time.monotonic() < end:
                if not twist(mark, vx, vy, vyaw):
                    return False
                if observe:
                    observe(rpc("robot.subscribe", hz=50))
                time.sleep(min(0.04, max(0, end - time.monotonic())))
        finally:
            stop()
        return True


def main():
    parser = argparse.ArgumentParser()
    cmd = parser.add_subparsers(dest="action", required=True)
    start = cmd.add_parser("run")
    start.add_argument("mode", choices=("read", "shadow", "bench", "ground"))
    start.add_argument("--record", type=Path)
    start.add_argument(
        "--six-face",
        action=argparse.BooleanOptionalAction,
        help="覆盖当前 PDB 补正开关",
    )
    go = cmd.add_parser("move")
    go.add_argument("vx", type=float)
    go.add_argument("seconds", type=float)
    go.add_argument("--vy", type=float, default=0.0)
    go.add_argument("--yaw", type=float, default=0.0)
    for name in (
        "hold",
        "init",
        "steps",
        "enable",
        "disable",
        "stop",
        "relax",
        "status",
    ):
        cmd.add_parser(name)
    args = parser.parse_args()
    if args.action == "run":

        def stop(*_):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGHUP, stop)
        return run(args.mode, args.record, args.six_face)
    if args.action == "move":
        return int(not move(args.vx, args.yaw, args.seconds, args.vy))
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
                        "six_face",
                    )
                }
            )
        )
        print(json.dumps(rpc("robot.health")))
        return
    if args.action in ("stop", "disable", "relax"):
        result = stop()
        if args.action == "stop":
            print(result)
            return int(not result["accepted"])
    if args.action == "steps":
        return int(not move(0.16, 0.0, 2.0))
    if args.action == "hold":
        reply = rpc("gateway.hold")
    elif args.action in ("enable", "disable"):
        reply = rpc("robot.enable", on=args.action == "enable")
    else:
        reply = rpc("robot." + args.action)
    print(reply)
    return int(not reply["accepted"])


if __name__ == "__main__":
    raise SystemExit(main())
