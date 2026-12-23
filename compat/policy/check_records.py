#!/usr/bin/env python3
"""Regression checks against the captured board records, without a device."""

import sys
from pathlib import Path

from preflight import FAIL, NT, PASS, evaluate, rows

root = Path(sys.argv[1])
for name, replay, n in [("sync0", "replay_A", 150), ("async1", "replay_B", 27)]:
    report = evaluate(root / name)
    assert report["conclusions"] == {"runtime": PASS, "startup": FAIL, "motion": FAIL}
    assert report["checks"]["virtual_conversion"] == PASS
    assert report["checks"]["physical_limits"] == NT
    assert report["policy_count"] == n
    assert report["errors"]["written"] == 0
    assert sum(abs(j["off_deg"]) > 100 for j in report["joints"]) == 9
    left = rows(root / name / "trace.jsonl")
    right = rows(root / replay / "trace.jsonl")
    for i, (a, b) in enumerate(zip(left, right, strict=True)):
        if i == 0:
            assert b["ramp_refusal"].startswith("right_hip_pitch")
        for key in (
            "obs",
            "raw",
            "label",
            "unfiltered",
            "filtered",
            "virtual",
            "counts",
        ):
            assert a[key] == b[key], (name, i, key)
    print(name, n, "ARM replay frames identical")
assert evaluate(root / "async0")["checks"]["completed"] == FAIL
assert evaluate(root / "async1")["checks"]["handover"] == FAIL
assert evaluate(root / "async1")["errors"]["clipped"] == 27
assert evaluate(root / "sync0")["checks"]["torque_off"] == PASS
for name in ("synth", "skills", "virtual_enable"):
    report = evaluate(root / name)
    assert report["conclusions"] == {"runtime": PASS, "startup": NT, "motion": NT}
    assert report["checks"]["obs61"] == PASS
print("Preflight regression OK")
