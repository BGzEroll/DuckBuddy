"""Attended A/B/A check. Run on the SBC from the active pdbctl directory."""
import json
import os
import runpy
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))
ctl = runpy.run_path("pdbctl")
require = ctl["require"]
magic = 0x41424131


class comparison(ctl["controller"]):
    def verify(self, meta):
        if meta["build"] != magic:
            return super().verify(meta)
        # The diagnostic APP exposes unscaled register bytes, not 1 kHz data.
        info = self.info()
        require(
            info["app"] and info["valid"]
            and all(info[k] == meta[k] for k in ("size", "crc", "build")),
            f"diagnostic APP did not start: {info}",
        )
        print("diagnostic", info, self.health(), flush=True)
        first = self.raw()
        time.sleep(0.05)
        second = self.raw()
        require(second[1] > first[1], f"no upstream quaternion: {second}")
        return info

    def raw(self):
        data = self.call(0x10, length=116)
        fields = struct.unpack("<4I3h3H3h14B30h4BI", data)
        require(fields[0] == magic and fields[2] == 0x80000000, "payload")
        return fields


def capture(path, sampler):
    with path.open("x") as f:
        for _ in range(160):
            print(json.dumps(sampler()), file=f)
            time.sleep(0.010)


def run(folder):
    os.umask(0o077)
    c = comparison()
    current = c.state["current"]
    require(c.state["phase"] == "verified" and current["build"] == 0, "release required")
    ctl["checked"](current)
    data = (folder / "compare.bin").read_bytes()
    diag = ctl["image"].check(data)
    require(diag["build"] == magic, "diagnostic image required")
    before = c.verify(current)
    print("before", before["info"], before["hz"], flush=True)
    capture(folder / "before.jsonl", c.sample)
    ctl["save"](diag["sha256"], data)
    # Keep current and previous pointing to the two release archives throughout.
    c.record("staging", staging=diag)
    try:
        c.program(diag)
        capture(folder / "upstream.jsonl", c.raw)
        print("diagnostic health", c.health(), flush=True)
    finally:
        if not c.lib.blocked():
            c.record("recovering")
            after = c.program(current)
            c.record("verified", staging=None, error=None)
            print("restored", after["info"], after["hz"], flush=True)
    time.sleep(2)
    capture(folder / "after.jsonl", c.sample)
    print("final health", c.health(), "torque off", len(c.inventory()))


if __name__ == "__main__":
    run(Path(sys.argv[1]))
