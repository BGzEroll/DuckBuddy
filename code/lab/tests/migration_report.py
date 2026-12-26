"""Audit the saved SWD mailbox TX/RX. No hardware access."""

import gzip
import json
import sys
from collections import defaultdict

from mixed import screen


def audit(path):
    with (gzip.open if path.endswith(".gz") else open)(path, "rt") as f:
        lines = [json.loads(line) for line in f]
    assert len(lines) % 2 == 0
    replies = defaultdict(list)
    writes = defaultdict(list)
    missing = defaultdict(set)
    mixed = set()
    original = {}
    for idx, (a, b) in enumerate(zip(lines[::2], lines[1::2])):
        assert (
            all(a[k] == b[k] for k in ("tx", "rate", "id", "write"))
            and b["complete"]
            and not b["status"]
        )
        p = bytes.fromhex(a["tx"])
        data = bytes.fromhex(b["rx"])
        rate, sid = a["rate"], a["id"]
        assert (
            p[:2] == b"\xff\xff"
            and len(p) == 8
            and p[2:4] == bytes([sid, 4])
            and sid < 254
            and sid != 200
        )
        assert sum(p[2:]) % 256 == 255 and data[:8] == p
        op, addr, val = p[4:7]
        r = data[8:]
        writing = op == 3
        assert writing == a["write"]
        if not r:
            assert not writing and (op, addr, val) == (2, 40, 1)
            missing[rate].add(sid)
            continue
        assert (
            r[:3] == bytes([255, 255, sid])
            and r[3] == len(r) - 4
            and not r[4]
            and sum(r[2:]) % 256 == 255
        )
        d = r[5:-1]
        if sid in range(10, 25):
            mixed.update(((rate, p), (rate, r)))
        if writing:
            assert not d and sid in original
            last = replies[sid][-1]
            assert last["rate"] == rate and not last["torque"]
            assert (rate, addr, val, last["lock"]) == [
                (0, 55, 0, 1),
                (0, 6, 1, 0),
                (1, 55, 1, 0),
            ][len(writes[sid])]
            writes[sid].append(
                {
                    "index": idx,
                    "rate": rate,
                    "address": addr,
                    "value": val,
                    "ack": r.hex(),
                }
            )
        else:
            assert op == 2 and len(d) == val
            if addr == 40:
                assert d == b"\0"
                continue
            assert (
                addr == 0
                and val == 56
                and d[:7] == bytes([3, 46, 0, 10, 31, sid, rate])
                and d[7] == 253
                and d[40] == 0
            )
            if sid not in original:
                assert not rate and d[55] == 1
                original[sid] = d
            ref = original[sid]
            assert d[:6] == ref[:6] and d[7:55] == ref[7:55]
            replies[sid].append(
                {"index": idx, "rate": rate, "lock": d[55], "torque": d[40]}
            )
    ids = set(range(10, 25))
    assert set(original) == ids == set(writes)
    assert all(missing[k] == set(range(254)) - {200} - ids for k in [0, 1])
    assert all(screen(p, 0.5 if rate else 2) for rate, p in mixed)
    for i in ids:
        assert len(writes[i]) == 3
        last = replies[i][-1]
        assert (
            last["index"] > writes[i][-1]["index"] and last["rate"] == last["lock"] == 1
        )
    return {
        "transactions": len(lines) // 2,
        "writes": sum(map(len, writes.values())),
        "screened": len(mixed),
        "servos": {
            i: {
                "start": replies[i][0],
                "writes": writes[i],
                "end": replies[i][-1],
                "other_bytes_equal": True,
            }
            for i in sorted(ids)
        },
    }


if __name__ == "__main__":
    print(json.dumps(audit(sys.argv[1]), indent=2))
