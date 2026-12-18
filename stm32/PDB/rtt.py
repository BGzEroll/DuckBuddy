"""SWD 断开后 OpenOCD 可能仍接受 TCP 连接，但已停止读取 RTT。"""
import socket
import subprocess
import sys
import time


def watch(probe):
    # 首次连接需要等待 CMSIS-DAP 初始化及 RTT 控制块搜索。
    deadline = time.monotonic() + 8
    while probe.poll() is None and time.monotonic() < deadline:
        try:
            stream = socket.create_connection(("127.0.0.1", 9090), timeout=2)
        except ConnectionRefusedError:
            time.sleep(0.2)
            continue
        with stream:
            while True:
                try:
                    data = stream.recv(4096)
                except TimeoutError:
                    # 先让原进程恢复轮询，保留当前 SWD 会话。
                    print("RTT 无数据，重新启动读取…", file=sys.stderr)
                    probe.stdin.write(b"rtt stop; rtt start\x1a")
                    probe.stdin.flush()
                    data = stream.recv(4096)
                if not data:
                    return


def run():
    while True:
        probe = subprocess.Popen(sys.argv[1:], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)
        try:
            watch(probe)
        except OSError as error:
            print(f"RTT 读取中断，{error}", file=sys.stderr)
        finally:
            if probe.poll() is None:
                probe.terminate()
                try:
                    probe.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    probe.kill()
                    probe.wait()
        print("正在重新连接 SWD 和 RTT…", file=sys.stderr)
        time.sleep(1)


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        pass
