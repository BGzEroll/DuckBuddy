"""Independent wire audit. No serial access."""

import binascii
import gzip
import json
import struct
import sys
from pathlib import Path


def encode(op, seq, data=b"", reply=True):
    body = struct.pack("<BBH", 200, op, seq) + data
    body += struct.pack(">H", binascii.crc_hqx(body, 65535))
    out = bytearray()
    for run in body.split(b"\xff"):
        while len(run) >= 254:
            out.extend(b"\0" + run[:254])
            run = run[254:]
        out.append(254 - len(run))
        out.extend(run)
    n = len(out) + 4
    return (b"\xd5R" if reply else b"\0\xd5Q") + bytes([n % 128, n // 128]) + out


def decode(b, reply):
    p = b if reply else b[1:]
    assert len(p) == p[2] + 128 * p[3] and 255 not in b
    i = 4
    body = bytearray()
    while i < len(p):
        n = 255 - p[i]
        body.extend(p[i + 1 : i + n])
        i += n
        if n != 255 and i < len(p):
            body.append(255)
    assert i == len(p)
    op, seq = body[1], int.from_bytes(body[2:4], "little")
    data = bytes(body[4:-2])
    assert encode(op, seq, data, reply) == b
    return op, seq, data


def audit(path):
    tx = None
    results = {
        "tx": 0,
        "rx": 0,
        "fault": 0,
        "ids": {},
        "missing": {},
        "operations": {},
        "device_errors": 0,
    }
    with (gzip.open if str(path).endswith(".gz") else open)(path, "rb") as f:
        while header := f.read(11):
            _ts, kind, n = struct.unpack("<QcH", header)
            b = f.read(n)
            assert len(b) == n
            if kind == b"S":
                results.setdefault("counters", []).append(struct.unpack("<8Q", b))
            if kind == b"T":
                assert not tx and b[0] == 0
                tx = b
                results["tx"] += 1
                servo = tx[1:3] == b"\xff\xff"
                if servo:
                    assert sum(b[3:]) % 256 == 255 and b[4] + 5 == n
                    op = b[5]
                    if op == 1:
                        assert n == 7
                        ids = b[3:4]
                        addr, width = 0, 0
                    elif op == 2:
                        addr, width = b[6:8]
                        ids = b[3:4]
                        assert n == 9 and 0 < width <= 71 - addr
                    else:
                        addr, width = b[6:8]
                        ids = b[8:-1]
                        assert (
                            b[3] == 254
                            and op == 130
                            and (
                                (addr == 56 and width in [4, 15])
                                or (addr == 62 and width == 9)
                            )
                        )
                    assert (
                        len(ids) == len(set(ids))
                        and 1 <= len(ids) <= 15
                        and (
                            set(ids) <= set(range(10, 25))
                            or (op == 1 and ids == bytes([86]))
                        )
                    )
                else:
                    op, seq, data = decode(b, False)
                    assert op in [
                        1,
                        2,
                        16,
                        17,
                        33,
                        34,
                        35,
                        36,
                        112,
                        113,
                        114,
                        115,
                        116,
                        117,
                    ]
                    assert len(data) == {114: 16, 115: 260}.get(op, 0)
                ops = results["operations"]
                ops[op] = ops.get(op, 0) + 1
            if kind in (b"R", b"F"):
                assert tx
                fault = kind == b"F"
                results["fault" if fault else "rx"] += 1
                if servo:
                    for i, sid in enumerate(ids):
                        r = b[i * (width + 6) : (i + 1) * (width + 6)]
                        valid = (
                            len(r) == width + 6
                            and r[:4] == bytes([255, 255, sid, width + 2])
                            and sum(r[2:]) % 256 == 255
                        )
                        assert valid or fault
                        key = "ids" if valid else "missing"
                        results[key][sid] = results[key].get(sid, 0) + 1
                        if valid:
                            results["device_errors"] += int(r[4] != 0)
                            if addr <= 40 < addr + width:
                                assert r[5 + 40 - addr] == 0
                elif not fault:
                    assert decode(b, True)[:2] == (op, seq)
                tx = None
    results["pending"] = bool(tx)
    return results


if __name__ == "__main__":
    print(json.dumps({Path(x).name: audit(x) for x in sys.argv[1:]}, indent=2))
