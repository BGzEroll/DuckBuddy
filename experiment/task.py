"""控制端仅交接进程的 socket，不持有 UART。"""

import array
import hashlib
from pathlib import Path
import socket
import subprocess
import sys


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


def request(command, files=()):
    client = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    client.bind("")
    ancillary = []
    if command == "job":
        if not 1 <= len(files) <= 2:
            raise ValueError("指定一个控制器，可再指定一个候选版本")
        workers = [candidate(path) for path in files]
        command += " " + " ".join(x[0] for x in workers)
        fds = array.array("i", [x[1].fileno() for x in workers])
        ancillary = [(socket.SOL_SOCKET, socket.SCM_RIGHTS, fds)]
    client.sendmsg([command.encode()], ancillary, 0, "holder.sock")
    return client


if __name__ == "__main__":
    try:
        control = request(sys.argv[1], sys.argv[2:])
    except (RuntimeError, OSError, ValueError) as error:
        sys.exit(str(error))
    with control as channel:
        reply = channel.recv(1024).decode()
        print(reply)
        sys.exit(not reply.startswith("ok "))
