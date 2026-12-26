"""One SWD owner, no automatic retries. The host UART must be quarantined."""

import argparse
import json
import os
import socket
import struct
import subprocess
import time
from pathlib import Path

READY, SEND, DONE = 0x4455434B, 0x53454E44, 0x444F4E45
BOX = 0x20001F00


def require(condition, why):
    if not condition:
        raise RuntimeError(why)


class Probe:
    def __init__(self):
        self.sock = socket.create_connection(("127.0.0.1", 19666), timeout=3)
        require(self.read(BOX) in (READY, DONE), "mailbox not ready")

    def command(self, cmd):
        self.sock.sendall(cmd.encode() + b"\x1a")
        data = b""
        while not data.endswith(b"\x1a"):
            b = self.sock.recv(4096)
            require(b, "OpenOCD closed")
            data += b
        return data[:-1].decode().strip()

    def read(self, addr):
        return int(self.command(f"mrw {addr}"), 0)

    def __call__(self, rate, packet):
        lo, hi = struct.unpack("<II", packet)
        require(self.read(BOX) in (READY, DONE), "pending transaction")
        self.command(f"write_memory {BOX + 4} 32 {{{rate} {lo} {hi}}}")
        require(self.words(BOX + 4, 3) == [rate, lo, hi], "SWD staging")
        self.command(f"mww {BOX} {SEND}")
        time.sleep(0.009)
        require(self.read(BOX) == DONE, "unknown handover")
        status, n = self.words(BOX + 16, 2)
        require(n <= 128, "capture length")
        rx = (
            b"".join(struct.pack("<I", v) for v in self.words(BOX + 24, (n + 3) // 4))
            if n
            else b""
        )
        return status, rx[:n]

    def words(self, addr, n):
        return [int(x, 0) for x in self.command(f"read_memory {addr} 32 {n}").split()]


def frame(i, op, reg, value):
    body = bytes((i, 4, op, reg, value))
    return b"\xff\xff" + body + bytes([~sum(body) & 255])


class Fleet:
    def __init__(self, probe, path):
        self.probe = probe
        self.path = path
        self.history = (
            [json.loads(line) for line in path.read_text().splitlines()]
            if path.exists()
            else []
        )
        if self.history:
            require(
                "rx" in self.history[-1] and self.history[-1].get("complete"),
                "unresolved transaction",
            )
        self.log = path.open("a")

    def save(self, obj):
        obj["time_ns"] = time.time_ns()
        self.log.write(json.dumps(obj) + "\n")
        self.log.flush()
        os.fsync(self.log.fileno())
        self.history.append(obj)

    def access(self, rate, i, reg, value, write=False, absent=False):
        tx = frame(i, 3 if write else 2, reg, value)
        item = {"id": i, "rate": rate, "tx": tx.hex(), "write": write}
        self.save(item)
        status, data = self.probe(rate, tx)
        rx = data[8:]
        n = 0 if write else value
        ok = (
            not status
            and data[:8] == tx
            and (
                (not rx and absent)
                or (
                    len(rx) == n + 6
                    and rx[:5] == bytes([255, 255, i, n + 2, 0])
                    and sum(rx[2:]) % 256 == 255
                )
            )
        )
        self.save(dict(**item, rx=data.hex(), status=status, complete=ok))
        require(ok, f"ID {i} {rate} status={status} rx={data.hex()}")
        if write:
            time.sleep(0.025)
        return rx[5:-1]

    def read(self, rate, i, lock=1):
        r = self.access(rate, i, 0, 56)
        require(
            r[:7] == bytes([3, 46, 0, 10, 31, i, rate])
            and r[8] <= 1
            and not r[33]
            and not r[40]
            and r[55] == lock,
            f"ID {i} unsafe identity/rate/torque/lock {r.hex()}",
        )
        return r

    def discover(self, rate):
        ids = []
        for i in range(254):
            if i == 200:
                continue
            torque = self.access(rate, i, 40, 1, absent=True)
            if torque:
                require(torque == b"\0", f"ID {i} torque nonzero")
                ids.append(i)
        require(ids in [list(range(10, 25)), list(range(86, 101))], f"roster {ids}")
        rows = {i: self.read(rate, i) for i in ids}
        require(not any(r[7] in rows for r in rows.values()), "secondary ID conflict")
        return rows

    def migrate(self, rows, target):
        require(target in rows, "bad target")
        require(
            len(rows) == 15 and not any(r[7] in rows for r in rows.values()), "roster"
        )
        for i, row in rows.items():
            require(self.read(row[6], i) == row, f"ID {i} drift")
        r = rows[target]
        if r[6] == 1:
            return
        require(
            not any(
                x["id"] == target and x["write"] and bytes.fromhex(x["tx"])[5] == 6
                for x in self.history
            ),
            "baud write already attempted, reconcile",
        )

        def put(rate, reg, val):
            self.access(
                rate, target, reg, val, write=True, absent=(reg == 6 or r[8] == 0)
            )

        require(self.read(0, target) == r, "target precheck")
        put(0, 55, 0)
        require(self.read(0, target, 0) == r[:-1] + b"\0", "unlock")
        put(0, 6, 1)
        # Only once, after TC, full echo and the EEPROM wait. No write on silence.
        new = self.read(1, target, 0)
        expected = r[:6] + b"\1" + r[7:]
        require(new == expected[:-1] + b"\0", "unexpected persistent change")
        put(1, 55, 1)
        require(self.read(1, target) == expected, "lock")
        rows[target] = expected
        for i, row in rows.items():
            require(self.read(row[6], i) == row, f"ID {i} postcheck")

    def reconcile(self, rows):
        # Reconstruct ownership only for IDs with a recorded program transaction.
        for i, r in rows.items():
            writes = [
                bytes.fromhex(x["tx"])[5:]
                for x in self.history
                if x["id"] == i and x["write"]
            ]
            changed = any(w[0] == 6 for w in writes)
            rate = 1 if changed else r[6]
            expected = r[:6] + bytes([rate]) + r[7:]
            got = self.access(rate, i, 0, 56)
            require(got[:-1] == expected[:-1] and got[55] in (0, 1), f"{i} mismatch")
            if not got[55]:
                require(
                    writes and writes[-1][:2] in [b"7\0", b"\6\1"], "unexplained unlock"
                )
                self.access(rate, i, 55, 1, write=True, absent=(r[8] == 0))
                require(self.read(rate, i) == expected, "relock")
            rows[i] = expected


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("board")
    parser.add_argument("folder", type=Path)
    parser.add_argument(
        "action", choices=["inventory", "inventory500", "pilot", "rest", "verify"]
    )
    args = parser.parse_args()
    subprocess.run(
        [
            "ssh",
            args.board,
            """test "$(stat -c %a /dev/pdb-uart7)" = 0 &&
        test "$(cat /sys/module/pdb_uart/refcnt)" = 0 &&
        test ! -e /run/duckbuddy-enable-motion && test ! -s /dev/shm/duck-policy.transaction &&
        test ! -s /run/duck-gateway/transaction && ! pgrep -x robotd""",
        ],
        check=True,
    )
    args.folder.mkdir(exist_ok=True)
    fleet = Fleet(Probe(), args.folder / "wire.jsonl")
    saved = args.folder / "before.json"
    if args.action.startswith("inventory"):
        require(not saved.exists(), "inventory exists")
        rows = fleet.discover(int(args.action == "inventory500"))
        with saved.open("x") as out:
            json.dump({i: r.hex() for i, r in rows.items()}, out)
            out.flush()
            os.fsync(out.fileno())
    else:
        rows = {
            int(i): bytes.fromhex(x) for i, x in json.loads(saved.read_text()).items()
        }
        if args.action == "verify":
            require(
                fleet.discover(1)
                == {i: r[:6] + b"\1" + r[7:] for i, r in rows.items()},
                "final mismatch",
            )
            print("all 15 verified")
            return
        fleet.reconcile(rows)
        first = min(rows)
        if args.action == "pilot":
            fleet.migrate(rows, first)
        else:
            require(rows[first][6] == 1, "pilot first")
            for i in rows:
                if not rows[i][6]:
                    fleet.migrate(rows, i)
                    print("verified", i, flush=True)
    print({i: [r[6], r[7], r[40], r[55]] for i, r in rows.items()})


if __name__ == "__main__":
    main()
