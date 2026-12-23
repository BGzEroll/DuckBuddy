"""Verify workbench read endpoints only. Never starts a daemon or changes calibration."""

import json
import time
import urllib.request

from workbench_test import call, op

a = op("gateway")
assert a["backend"] == "gateway-read-only"
found = op("scan", lo=0, hi=253)["found"]
ids = [r["id"] for r in found if not r.get("imu")]
assert sorted(ids) == list(range(10, 25))
rows = [op("read_regs", id=i) for i in ids]
assert call("/api/calib/start", {})["port"] == 8781
for _ in range(60):
    view = call("/state", port=8781)
    if view["policy"] == "read_only" and view["age"] is not None and view["age"] < 0.5:
        break
    time.sleep(0.1)
else:
    raise AssertionError("no live subscription")
print(
    json.dumps(
        dict(
            backend=a["backend"],
            ids=ids,
            read_registers=len(rows),
            policy=view["policy"],
            joints=view["joints"],
            gravity=view["gravity"],
            age=view["age"],
            revision=view["calib"]["path"],
        )
    ),
    flush=True,
)
for pose in ("live", "zero", "home"):
    with urllib.request.urlopen("http://localhost:8781/frame?pose=" + pose) as response:
        data = response.read()
        assert data.startswith(b"\xff\xd8")
        print(pose, len(data), file=__import__("sys").stderr)
