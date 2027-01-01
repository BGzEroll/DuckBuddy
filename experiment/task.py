"""控制端仅交接进程的 socket，不持有 UART。"""

import array
import hashlib
from pathlib import Path
import socket
import subprocess
import sys
import time


def candidate(path):
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    digest = hashlib.sha256(Path(path).read_bytes()).hexdigest()[:16]
    with b:
        subprocess.Popen(
            [str(Path(path).resolve())],
            stdin=b,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
    a.settimeout(5)
    if a.recv(64) != b"ready":
        raise RuntimeError(f"{digest} 启动失败")
    return digest, a


def request(command, files=(), *, workers=None, cue=False):
    client = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    client.bind("")
    ancillary = []
    if command == "job":
        if workers is None:
            if not 1 <= len(files) <= 2:
                raise ValueError("指定一个控制器，可再指定一个候选版本")
            workers = [candidate(path) for path in files]
        command += " " + " ".join(x[0] for x in workers)
        fds = array.array("i", [x[1].fileno() for x in workers])
        ancillary = [(socket.SOL_SOCKET, socket.SCM_RIGHTS, fds)]
    payload = [command.encode()]
    if cue:
        print("CUE", flush=True)
        # 提示只向外发送。倒计时和实际下发都在板端，网页不参与控制。
        time.sleep(5)
    client.sendmsg(payload, ancillary, 0, "holder.sock")
    return client


def run(command, files, *, workers=None, cue=False):
    if command in ("hold", "adjust"):
        command = " ".join([command, *files])
    follow = command == "cycle"
    with request("job" if follow else command, files, workers=workers, cue=cue) as channel:
        reply = channel.recv(1024).decode()
    print(reply, flush=True)
    if not reply.startswith("ok "):
        return 1
    if not follow:
        return 0
    # 只查询归属变化。任务和交接都在独立持有者内完成，客户端离开也不丢失。
    last = reply.split()[1]
    while last in ("up", "test", "down"):
        time.sleep(0.2)
        with request("status") as channel:
            reply = channel.recv(1024).decode()
        mode = reply.split()[1]
        if mode != last:
            print(reply, flush=True)
            last = mode
    return int(last != "seated" or "failed=1" in reply or f"completed={len(files)} " not in reply)


def assisted(command, files):
    if command not in ("cycle", "job"):
        return run(command, files, cue=True)
    if not 1 <= len(files) <= 2:
        raise ValueError("需要一个或两个候选")
    # 两个进程都预热完毕，再逐轮提示。断开时持有者保留本轮控制。
    workers = [candidate(path) for path in files]
    for i, worker in enumerate(workers):
        with request("status") as query:
            status = query.recv(1024).decode()
        if status.split()[1] not in ("idle", "seated", "paused") or "ready=1" not in status:
            sys.exit(status)
        follow = command == "cycle" or i + 1 < len(workers)
        if run("cycle" if follow else "job", files[i : i + 1], workers=[worker], cue=True):
            return 1
    return 0


if __name__ == "__main__":
    try:
        if sys.argv[1] == "assist":
            sys.exit(assisted(sys.argv[2], sys.argv[3:]))
        sys.exit(run(sys.argv[1], sys.argv[2:]))
    except (RuntimeError, OSError, ValueError) as error:
        sys.exit(str(error))
