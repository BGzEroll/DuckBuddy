"""固定大小 UDP 回显，独立发包节拍。"""

import select
import socket
import struct
import sys
import time

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.connect((sys.argv[2], 38657))
s.setblocking(False)
begin = time.monotonic_ns()
duration = int(sys.argv[3])
packets = duration * 100
i = 0
print("seq,rtt_ns")
while True:
    now = time.monotonic_ns()
    if i < packets and now >= begin + i * 10000000:
        s.send(struct.pack("!QQ", i, now) + bytes(1384))
        i += 1
    remaining = (
        begin
        + (duration * 1000000000 + 200000000 if i == packets else i * 10000000)
        - time.monotonic_ns()
    )
    if remaining <= 0 and i == packets:
        break
    if select.select([s], [], [], max(0, remaining / 1e9))[0]:
        seq, t = struct.unpack("!QQ", s.recv(1500)[:16])
        print(seq, time.monotonic_ns() - t, sep=",")
