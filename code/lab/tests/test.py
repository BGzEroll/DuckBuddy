import gzip
import json
import os
import pty
import struct
import subprocess
import sys
import tempfile
import time
import tty
from pathlib import Path

from wire import decode, encode

repo = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(repo / "code/pdb/tools"))
sys.path.insert(0, str(repo / "code/lab/servo_migration"))
import image
from migrate import Fleet

with gzip.open(repo / "docs/measurements/bringup/robotd.jsonl.gz") as fixture:
    rows = json.loads(fixture.readline())["registers"]
regs = {r[5]: bytearray(r) for r in rows}
golden = struct.pack(
    "<fIIQI7fIQI11fI",
    21.5,
    0x12345678,
    0,
    0x123456789ABCDEF0,
    0xFFFFFFF0,
    0.001,
    *range(1, 8),
    8,
    9,
    0.002,
    1,
    0,
    0,
    0,
    *range(10, 17),
)
assert encode(16, 65535, golden) == Path("golden.bin").read_bytes()
app = (repo / "code/pdb/build/pdb.bin").read_bytes()
for data in [
    (repo / "code/pdb/build" / p).read_bytes() for p in ("factory.bin", "boot.bin")
] + [app[:180], bytes(512), app[:192] + b"XXXX" + app[196:]]:
    try:
        image.check(data)
    except ValueError:
        continue
    raise AssertionError
print("independent golden 116/127 and wrong targets OK")


def status(i, data):
    b = bytes([i, len(data) + 2, 0]) + data
    return b"\xff\xff" + b + bytes([~sum(b) & 255])


def probe(rate, tx):
    i, _, op, addr, v = tx[2:7]
    assert sum(tx[2:]) % 256 == 255
    if i not in regs or regs[i][6] != rate:
        return 0, tx
    r = regs[i]
    if op == 2:
        return 0, tx + status(i, r[addr : addr + v])
    assert op == 3 and (addr == 55 or (addr == 6 and not r[55] and v == 1))
    r[addr] = v
    return 0, tx if addr == 6 else tx + status(i, b"")


with tempfile.TemporaryDirectory() as folder:
    log = Path(folder) / "log"
    fleet = Fleet(probe, log)
    before = fleet.discover(0)
    fleet.migrate(before, 10)
    fleet = Fleet(probe, log)
    fleet.reconcile(before)
    for i in before:
        fleet.migrate(before, i)
    assert fleet.discover(1) == before
    assert len([x for x in fleet.history if x["write"] and "rx" in x]) == 45
print("mixed fleet pilot, no baud ACK, resume and final verification OK")


def exchange(b):
    if b[1] == 255:
        if b[5] == 1:
            return status(b[3], b"") if b[3] != 24 else b""
        if b[5] == 3:
            assert b[3] == 10 and b[6:8] == bytes([40, 0])
            return status(10, b"")
        if b[5] == 0x83:
            assert b[6:-1] == bytes([40, 1, 10, 0, 11, 0])
            return b""
        ids = b[3:4] if b[5] == 2 else b[8:-1]
        return b"".join(status(i, regs[i][b[6] : b[6] + b[7]]) for i in ids)
    op, seq, _data = decode(b, False)
    if op == 1:
        return encode(
            op, seq, struct.pack("<9I", 1, 1, 0, 0, 0, 0, image.tag, image.app, 0)
        )
    if op == 16:
        b = bytearray(golden)
        b[8] = 3
        for off in [4, 20, 64]:
            struct.pack_into("<I", b, off, 3000)
        return encode(op, seq, b)
    return encode(op, seq, bytes(36 if op == 113 else 1))


for case in range(8):
    master, slave = pty.openpty()
    tty.setraw(slave)
    with tempfile.TemporaryDirectory() as folder:
        mark = Path(folder) / "mark"
        proc = subprocess.Popen(["./pty", os.ttyname(slave), mark, str(case)])
        for _ in range(36 if not case else {6: 3, 7: 2}.get(case, 1)):
            b = os.read(master, 512)
            reply = exchange(b)
            if case == 1:
                reply = reply[:-1]
            if case == 2:
                reply = reply[:-1] + bytes([reply[-1] ^ 2])
            if case == 3:
                reply = encode(113, 0, bytes(36))
            if case == 4:
                reply = b"\0" + reply
            if case == 5:
                reply = b""
            if reply:
                os.write(master, reply[:3])
                time.sleep(0.0003)
                os.write(master, reply[3:])
        assert proc.wait(timeout=2) == 0
        assert mark.stat().st_size == int(0 < case < 6)
    os.close(slave)
    os.close(master)
print("PTY fragments, truncated, CRC, replay, insertion, silent and interlock OK")
