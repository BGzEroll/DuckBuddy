#!/usr/bin/env python3
"""Cross-check saved ARM outputs with an independent ONNX Runtime on identical inputs."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort

SLOTS = {
    "stand": "standup",
    "walk": "walk",
    "settle": "walk",
    "sit": "m6_sitstand",
    "rise": "m6_sitstand",
    "ground_pick": "m6_ground-pick",
    "roulade": "m6_roulade",
}


def compare(paths):
    root = Path(__file__).parent / "build" / "policies"
    sessions = {}
    report = {"reference_ort": ort.__version__, "models": {}}
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    for entry in (Path(__file__).parent / "models.sha256").read_text().splitlines():
        digest, name = entry.split()
        if not name.endswith(".onnx"):
            continue
        model = root / Path(name).name
        assert hashlib.sha256(model.read_bytes()).hexdigest() == digest
        session = ort.InferenceSession(
            str(model), options, providers=["CPUExecutionProvider"]
        )
        assert [
            (t.name, t.shape, t.type)
            for t in session.get_inputs() + session.get_outputs()
        ] == [("obs", [1, 61], "tensor(float)"), ("actions", [1, 14], "tensor(float)")]
        key = next(
            slot
            for slot in set(SLOTS.values())
            if model.name.startswith("hd1910_" + slot + "_")
        )
        sessions[key] = session
        report["models"][key] = {"file": model.name, "frames": 0, "max_abs": 0.0}
    for path in paths:
        with path.open() as f:
            for line in f:
                row = json.loads(line)
                slot = SLOTS[row["label"]]
                obs = np.array([row["obs"]], dtype=np.float32)
                pred = sessions[slot].run(["actions"], {"obs": obs})[0][0]
                raw = np.array(row["raw"], dtype=np.float32)
                err = float(np.max(abs(pred - raw)))
                np.testing.assert_allclose(raw, pred, atol=2e-5, rtol=2e-5)
                info = report["models"][slot]
                info["frames"] += 1
                info["max_abs"] = max(err, info["max_abs"])
    return report


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("traces", type=Path, nargs="+")
    print(json.dumps(compare(cli.parse_args().traces), indent=2))
