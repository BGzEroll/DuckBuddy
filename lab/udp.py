"""在开发机单次启动回显服务，板上用 client 测 RTT。仅使用固定载荷。"""

import socket
import sys
import time

mode, peer = sys.argv[1:3]
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
port = 38657
s.connect((peer, port))
addr = s.getsockname()[0]
s.close()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
if mode == "echo":
    s.bind((addr, port))
    s.settimeout(60)
    while True:
        try:
            buf, source = s.recvfrom(1500)
        except TimeoutError:
            break
        if source[0] == peer:
            s.sendto(buf, source)
else:
    s.connect((peer, port))
    s.settimeout(0.025)
    print("seq,ns,bytes")
    due = time.monotonic()
    for i in range(int(sys.argv[3])):
        buf = i.to_bytes(4, "little") + bytes((60, 1396)[(i // 500) % 2])
        time.sleep(max(0, due - time.monotonic()))
        t = time.monotonic_ns()
        s.send(buf)
        try:
            while s.recv(1500) != buf:
                pass
            dt = time.monotonic_ns() - t
        except TimeoutError:
            dt = -1
        print(i, dt, len(buf), sep=",")
        due = max(due + 0.005, time.monotonic())
