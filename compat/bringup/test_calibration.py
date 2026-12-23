"""Exercise promotion and rollback only in a disposable, device-free directory."""

import importlib.util
import json
import shutil
import sys
import tempfile
import tomllib
from pathlib import Path

here = Path(__file__).resolve().parent


def refused(work):
    try:
        work()
    except ValueError:
        return
    raise AssertionError("must refuse")


with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp)
    for f in ("calibration_store.py", "mapping.toml", "model.json", "walk-hd1910.toml"):
        shutil.copy(here / "build/stage" / f, path)
    spec = importlib.util.spec_from_file_location(
        "store", path / "calibration_store.py"
    )
    store = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(store)
    orig = store.initialize()
    m = orig["mapping"]
    rev = orig["revision"]
    ids = m["id"].copy()
    ids[0], ids[1] = ids[1], ids[0]
    offsets = m["offset"].copy()
    offsets[6] = -10
    denied = lambda: store.draft([10] * 15, m["sign"], offsets, rev)
    refused(denied)
    replay = store.draft(ids, m["sign"], offsets, rev, replay=True)
    refused(lambda: store.select(store.DRAFT, replay["revision"]))
    d = store.draft(ids, m["sign"], offsets, rev)
    refused(lambda: store.select(store.CURRENT, d["revision"]))
    assert store.read() == orig
    record = {
        "date": "simulation",
        "operator": "mock",
        "draft": d["revision"],
        "joints": {},
    }
    for name, sid in zip(m["joint"], ids, strict=True):
        record["joints"][name] = dict(
            id=sid,
            id_checked=True,
            zero_checked=True,
            direction_checked=True,
            limits_checked=True,
            limit_rad=[-1, 1],
        )
    verified = store.verify(d["revision"], record)
    current = store.read()
    assert current["mapping"]["id"] == ids and current["state"] == "verified"
    a = tomllib.loads((store.CURRENT / "robotd.toml").read_text())["bus"]
    b = tomllib.loads((store.CURRENT / "mapping.toml").read_text())
    assert (
        a["joint_ids"] == b["id"] == ids
        and a["joint_offsets"] == b["offset"] == offsets
    )
    refused(lambda: store.draft(ids, m["sign"], offsets, rev))
    store.select(store.CURRENT, rev)
    assert store.read() == orig
    log = Path(sys.argv[1]).read_text()
    assert (
        "Python scan, IMU, health, mapping, EEPROM, wiggle, torque and relax OK" in log
    )
    assert (
        "test_bad_readback_restores_centres_and_keeps_config" in log
        and "Ran 2 tests" in log
        and "FAILED" not in log
    )
    print(
        json.dumps(
            dict(
                source="offline fixtures only",
                restore=True,
                mapping=True,
                eeprom_rollback=True,
                pty=True,
            ),
            indent=2,
        )
    )
