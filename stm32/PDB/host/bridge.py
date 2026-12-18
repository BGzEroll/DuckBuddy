"""把 Linux CMSIS-DAP 读取器的二进制输出分发给本机网页与记录工具。"""
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time


def device():
    for entry in Path("/sys/bus/usb/devices").glob("*/idVendor"):
        path = entry.parent
        if entry.read_text().strip() == "0d28" and (path/"idProduct").read_text().strip() == "0204":
            bus = int((path/"busnum").read_text())
            dev = int((path/"devnum").read_text())
            return f"/dev/bus/usb/{bus:03}/{dev:03}"


def serve(server, probe):
    clients = []
    last = time.monotonic()
    try:
        while time.monotonic() - last < 2:
            ready, _, _ = select.select([server, probe.stdout], [], [], 2)
            if not ready:
                return
            if server in ready:
                client, _ = server.accept()
                client.settimeout(0.02)
                clients.append(client)
            if probe.stdout in ready:
                chunk = os.read(probe.stdout.fileno(), 8192)
                if not chunk:
                    return
                last = time.monotonic()
                for client in clients[:]:
                    try:
                        client.sendall(chunk)
                    except OSError:
                        client.close()
                        clients.remove(client)
    finally:
        for client in clients:
            client.close()
        probe.kill()
        probe.wait()


if __name__ == "__main__":
    try:
        with socket.create_server(("127.0.0.1", 9090)) as server:
            while True:
                try:
                    path = device()
                except FileNotFoundError:  # USB 在枚举时断开
                    path = None
                if path:
                    print(f"CMSIS-DAP {path} → RTT 9090", flush=True)
                    serve(server, subprocess.Popen(["build/dap", path, sys.argv[1]], stdout=subprocess.PIPE))
                time.sleep(1)
    except KeyboardInterrupt:
        pass
