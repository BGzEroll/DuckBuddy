"""Independent cycle, IAP and on-wire timing audit, including non-consumed cycles."""

import gzip
import json
import struct
import sys
from collections import Counter, defaultdict
from pathlib import Path

from report import dist
from wire import decode


def records(path):
    with (gzip.open if str(path).endswith(".gz") else open)(path, "rb") as f:
        while header := f.read(11):
            stamp, kind, n = struct.unpack("<QcH", header)
            body = f.read(n)
            assert len(body) == n
            yield stamp, kind, body


def iap(path):
    result = []
    for t, k, b in records(path):
        if k == b"T":
            pdb = b[1] != 255
            if pdb:
                op, seq, body = decode(b, False)
                start = t
                length = len(b)
                if op == 114:
                    size = struct.unpack_from("<I", body, 8)[0]
                    write = []
                    packets = Counter()
                    begin = t
        if k == b"R" and pdb:
            assert decode(b, True)[:2] == (op, seq)
            duration = (t - start) / 1000
            if op == 114:
                erase = duration
            if op == 115:
                write.append(duration)
                packets[length] += 1
            if op == 116:
                result.append(
                    {
                        "bytes": size,
                        "erase_us": erase,
                        "write_us": dist(write),
                        "sizes": packets,
                        "finish_us": duration,
                        "total_ms": (t - begin) / 1e6,
                        "kib_s": size * 1e9 / 1024 / (t - begin),
                        "ack": decode(b, True)[2].hex(),
                    }
                )
    return result


def cycles(path, hz):
    stats = defaultdict(list)
    errors = Counter()
    prev = first = None
    total = skipped = 0
    snapshot = None
    last = 0
    for t, k, b in records(path):
        if k == b"T":
            if last:
                stats["idle_after_rx_us"].append((t - last) / 1000)
            tx = b
            start = t
        if k == b"R":
            last = t
            if tx[1] == 255:
                if tx[5] == 130:
                    stats[f"sync_{tx[7]}x{len(tx) - 9}_us"].append((t - start) / 1000)
                continue
            if len(b) != 127:
                continue
            op, seq, data = decode(b, True)
            assert op in (35, 16)
            stats["imu_us"].append((t - start) / 1000)
            stamp, status = struct.unpack_from("<II", data, 4)
            errors["status"] += status != (3 if op == 16 else 0)
            a = struct.unpack_from("<QI", data, 12)
            f = struct.unpack_from("<QI", data, 56)
            sample = (
                a[0],
                f[0],
                stamp,
                struct.unpack_from("<I", data, 52)[0],
                struct.unpack_from("<I", data, 112)[0],
            )
            for i, stream in enumerate((a, f)):
                name = ("axes", "fusion")[i]
                age = (stamp - stream[1]) % 2**32
                stats[name + "_age_us"].append(age)
                stats[name + "_age_bound_us"].append(age + (t - start) / 1000)
                errors[name + "_stale"] += age > (3000 if not i else 6000)
                if snapshot:
                    delta = (sample[i + 3] - snapshot[i + 3]) % 2**32
                    errors[name + "_gap"] += not (
                        0 < delta < 2**31
                        and stream[0] - snapshot[i] == (i + 1) * 46 * delta
                    )
            snapshot = sample
            stats["qnorm"].append(
                sum(v * v for v in struct.unpack_from("<4f", data, 72)) ** 0.5
            )
            stats["az"].append(struct.unpack_from("<f", data, 36)[0])
        if k == b"C":
            due, when, servo, end, tick, skipped, mask, slow = struct.unpack("<8Q", b)
            errors["incomplete"] += mask != 32767
            if tick == 1 and slow == 32767 and hz > 50:
                continue
            total += 1
            assert when <= servo <= end
            if first is None:
                first = when
            if prev is not None:
                stats["jitter_abs_us"].append(abs(when - prev - 1e9 / hz) / 1000)
            prev = when
            margin = (due + 1e9 / hz - end) / 1000
            stats["transaction_us"].append((end - when) / 1000)
            stats["wake_us"].append((when - due) / 1000)
            stats["margin_us"].append(margin)
            errors["overdue"] += int(margin < 0)
    elapsed = (prev - first) / 1e9 if total > 1 else 0
    return {
        "cycles": total,
        "seconds": elapsed,
        "hz": (total - 1) / elapsed if elapsed else None,
        "skipped": skipped,
        "errors": errors,
        "metrics": {k: dist(v) for k, v in stats.items()},
    }


if __name__ == "__main__":
    if sys.argv[1] == "iap":
        out = {Path(p).name: report for p in sys.argv[2:] if (report := iap(p))}
    else:
        out = cycles(sys.argv[1], int(sys.argv[2]))
    print(json.dumps(out, indent=2, allow_nan=False))
