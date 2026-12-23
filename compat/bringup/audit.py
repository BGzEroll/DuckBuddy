#!/usr/bin/env python3
"""Offline wire and same-observation checks. Does not reconstruct missing replies."""

import gzip
import json
import re
import sys
from pathlib import Path

import numpy as np
import onnxruntime as ort

root = Path(sys.argv[1])
models = Path(__file__).resolve().parent / "build/stage/policies"
config = ort.SessionOptions()
config.intra_op_num_threads = 1
stand = ort.InferenceSession(
    str(next(models.glob("hd1910_standup*.onnx"))),
    config,
    providers=["CPUExecutionProvider"],
)


def audit(folder):
    count = 0
    worst = 0.0
    with gzip.open(folder / "robotd.jsonl.gz", "rt") as log:
        start = json.loads(next(log))
        ids = start["ids"]
        for line in log:
            item = json.loads(line)
            s = item["sample"]
            sh = item["shadow"]
            assert not s["written"] and s["updated"] == 0x7FFF
            if sh:
                assert sh["policy"] == "stand" and len(sh["obs"]) == 61
                expected = stand.run(
                    ["actions"], dict(obs=np.asarray([sh["obs"]], dtype=np.float32))
                )[0][0]
                actual = np.asarray(sh["action"], dtype=np.float32)
                np.testing.assert_allclose(expected, actual, rtol=2e-5, atol=2e-5)
                count += 1
                worst = max(worst, float(np.max(abs(expected - actual))))
    report = dict(
        last_seq=s["seq"], last_request=s["request"], onnx_checked=count, max_abs=worst
    )
    fault = (folder / "fault.log").read_text()
    match = re.search(r"seq=(\d+) chunks=(\d+) rx=(\d+) tx=(\w+) rx=(\w*)", fault)
    if not match:
        return report
    seq, chunks, length, tx, rx = match.groups()
    data = bytes.fromhex(rx)
    assert len(data) == int(length)
    report.update(
        failed_request=int(seq),
        chunks=int(chunks),
        rx_bytes=len(data),
        tx_bytes=len(bytes.fromhex(tx)),
    )
    if not data:
        return report
    i = 0
    for sid, width in [(254, 23), *((sid, 21) for sid in ids)]:
        pkt = data[i : i + width]
        assert (
            pkt[:3] == bytes((255, 255, sid))
            and pkt[3] + 4 == width
            and sum(pkt[2:]) % 256 == 255
        )
        if sid != 254:
            assert pkt[4] == 0
        i += width
    b = data[i:]
    assert b[:2] == b"\xd5R"
    positions = [
        int.from_bytes(data[28 + j * 21 : 30 + j * 21], "little") for j in range(15)
    ]
    # Locate the data boundary using the contiguous copies of raw feedback.
    # No fabricated header, checksum or acknowledgement.
    matching = sum(
        b[2 + 19 * j : 17 + 19 * j] == data[28 + j * 21 : 43 + j * 21]
        for j in range(15)
    )
    report.update(
        servo_packets=15,
        servo_prefix_bytes=i,
        completion_bytes=len(b),
        length_field=b[2] + 128 * b[3],
        first_position=positions[0],
        matching_feedback_blocks=matching,
        expected_completion=[424, 425],
    )
    return report


print(
    json.dumps(
        {
            "ort": ort.__version__,
            "first": audit(root),
            "second": audit(root / "second"),
            "third": audit(root / "third"),
        },
        indent=2,
    )
)
