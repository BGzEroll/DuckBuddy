"""Attended maintenance only. Uses valid protocol frames and a confirmed SWD fallback."""

import json
import os
import runpy
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))
ctl = runpy.run_path("pdbctl")
image = ctl["image"]
c = ctl["Controller"]()
action = sys.argv[1]
if action not in ("stop", "crc", "watchdog"):
    raise ValueError(action)
data = Path(
    "/tmp/pdb-variants/test4.bin" if action == "watchdog" else "pdb.bin"
).read_bytes()
meta = image.check(data)
known = ctl["checked"](c.state["current"])
if known != Path("pdb.bin").read_bytes():
    raise ValueError("provisioned release required")
c.inventory()
if not c.info()["app"]:
    raise RuntimeError("expected APP")
c.call(0x70)
time.sleep(0.2)
if c.info(boot=True)["app"]:
    raise RuntimeError("expected Boot")
c.call(
    0x72,
    struct.pack(
        "<4I", image.tag, image.app, len(data), meta["crc"] ^ int(action == "crc")
    ),
)
for off in range(0, len(data), 256):
    c.call(0x73, struct.pack("<I", off) + data[off : off + 256].ljust(256, b"\xff"))
    if action == "stop" and off == 1024:
        print(json.dumps({"exit_after_ack": off + 256}), flush=True)
        os._exit(0)
try:
    c.call(0x74)
except RuntimeError as e:
    if action != "crc" or str(e) != "NAK 0x74":
        raise
    info = c.info()
    if info["app"] or info["valid"]:
        raise RuntimeError(info)
    print(json.dumps({"rejected": str(e), "info": info}))
else:
    if action != "watchdog":
        raise RuntimeError("bad CRC accepted")
    time.sleep(3.5)
    info = c.info()
    if info["app"] or not info["reset"] & 0x20000000:
        raise RuntimeError(info)
    print(json.dumps(info))
