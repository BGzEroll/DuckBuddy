"""Exercise the actual CLI transaction code with an isolated in-memory Boot."""

import runpy
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest.mock import patch

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parents[1] / "pdb/tools"))
module = runpy.run_path(str(here.parents[1] / "orangepi/tools/pdbctl"))
image = module["image"]
Controller = module["controller"]
path = here.parents[1] / "pdb/build/pdb.bin"
alternate = here.parent / "build/test1.bin"


class Model(Controller):
    def __init__(self):
        self.state = {}
        self.lib = self
        self.mode = 1
        self.active = image.check(path.read_bytes())
        self.count = 0
        self.failed = False
        self.drop = None
        self.locked = False
        self.bad_rate = False
        self.bad_inventory = False
        self.index = 0

    def blocked(self):
        return self.locked

    def inventory(self):
        if self.bad_inventory and self.count:
            raise module["inventory_error"]("torque")
        return []

    def info(self, boot=False):
        return {**self.active, "app": self.mode, "valid": self.mode}

    def health(self):
        return [3] + [0] * 5 + [self.index * 10000, self.index * 64000, 480]

    def call(self, op, data=b"", length=1):
        if op == 0x10:
            self.index += 1
            i = self.index
            stamp = (2**32 - 30000 + i * 10000) % 2**32
            return struct.pack(
                "<fIIQI7fIQI11fI",
                21.7,
                stamp,
                3,
                i * 460,
                stamp,
                0.001,
                *range(6),
                i * (8 if self.bad_rate else 10),
                i * 460,
                stamp,
                0.002,
                1,
                0,
                0,
                0,
                *range(6),
                i * 5,
            )
        if op == 0x70:
            self.mode = 0
        if op == 0x72:
            assert not self.mode
            self.count += 1
            self.buf = b""
            tag, addr, self.n, self.crc = struct.unpack("<4I", data)
            assert (tag, addr) == (image.tag, image.app)
        if op == 0x73:
            assert len(data) == 260 and int.from_bytes(data[:4], "little") == len(
                self.buf
            )
            self.buf += data[4:]
        if op == 0x74:
            assert zlib.crc32(self.buf[: self.n]) == self.crc
            if self.failed:
                self.failed = False
                raise RuntimeError("NAK")
            self.active = image.check(self.buf[: self.n])
            self.mode = 1
        if self.drop == op:
            self.locked = True
            raise RuntimeError("unknown transaction")
        return bytes(length)


class Tests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        module["save"].__globals__["store"] = Path(folder.name)
        self.c = Model()
        self.c.deploy("adopt", path)

    def test_archive(self):
        self.c.deploy("flash", alternate)
        self.c.deploy("rollback", None)
        self.c.deploy("recover", None)
        self.assertEqual(self.c.count, 2)
        self.assertEqual(self.c.state["current"]["build"], 0)
        self.assertEqual(self.c.state["previous"]["build"], 1)

    def test_rollback_once(self):
        self.c.failed = True
        with self.assertRaisesRegex(RuntimeError, "NAK"):
            self.c.deploy("flash", alternate)
        self.assertEqual(self.c.count, 2)
        self.assertEqual(self.c.state["phase"], "recovered")

    def test_bad_inventory(self):
        self.c.bad_inventory = True
        with self.assertRaisesRegex(RuntimeError, "torque"):
            self.c.deploy("flash", alternate)
        self.assertEqual(self.c.count, 1)

    def test_drift(self):
        self.c.bad_rate = True
        with self.assertRaisesRegex(RuntimeError, "ODR"):
            self.c.verify(self.c.active)

    def test_unknown(self):
        for op in (0x72, 0x73, 0x74):
            c = Model()
            c.deploy("adopt", path)
            c.drop = op
            with self.assertRaisesRegex(RuntimeError, "unknown"):
                c.deploy("flash", alternate)
            self.assertEqual(c.count, 1)
            self.assertEqual(c.state["phase"], "failed")


if __name__ == "__main__":
    with patch("time.sleep"):
        unittest.main()
