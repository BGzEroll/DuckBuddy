"""Exercise the r16 workbench against a replay unit, never a physical endpoint."""

import json
import time
import urllib.request
from urllib.error import HTTPError


def call(path, body=None, port=8780):
    try:
        with urllib.request.urlopen(
            f"http://127.0.0.1:{port}" + path,
            None if body is None else json.dumps(body).encode(),
            timeout=45,
        ) as r:
            return json.load(r)
    except HTTPError as e:
        if e.code != 403:
            raise
        return json.load(e)


def op(action, **kw):
    r = call("/api/call", dict(op=action, args=kw))
    assert r["ok"], r
    return r["result"]


def main():
    assert op("hello")["backend"] == "recording-replay"
    a = op("gateway")
    m = op("profile")["mapping"]
    found = op("scan", lo=0, hi=253)["found"]
    ids = [r["id"] for r in found if not r.get("imu")]
    assert sorted(ids) == sorted(m["id"])
    regs = [op("read_regs", id=i) for i in ids]
    assert all(r["summary"]["torque"] == 0 for r in regs)
    assert not call("/api/flash/run", dict(what="flash"))["ok"]
    assert not call("/api/usb/open", dict(port="unavailable"))["ok"]
    for key in (
        "wiggle",
        "center",
        "torque",
        "calibration_home",
        "set_baud",
        "set_id",
        "write_reg",
        "remap_ids",
        "relax_all",
        "enable_duck_services",
        "calibration_hold",
        "center_calibration",
    ):
        assert not call("/api/call", {"op": key})["ok"]
    assert call("/api/calib/start", {})["port"] == 8781

    def ja(path, body=None):
        return call("/" + path, body, 8781)

    for _ in range(40):
        state = ja("state")
        if (
            state["policy"] == "replay"
            and state["age"] is not None
            and state["age"] < 1
        ):
            break
        time.sleep(0.1)
    else:
        raise AssertionError("no recorded state")
    assert not state["hold_available"] and state["calib"]["ids"] == m["id"]
    for cmd in ("hold", "go-home"):
        assert not ja(cmd, {})["ok"]
    assert not ja("save", {"home": True})["ok"]
    for cmd, data in (
        ("reset", {}),
        ("zero", {"i": 0}),
        ("zero", {}),
        ("flip", {"i": 0}),
        ("nudge", {"i": 0, "deg": 0.5}),
        ("save", {}),
    ):
        assert ja(cmd, data)["ok"], cmd
    old = ja("state")["calib"]
    assert old["signs"][0] != m["sign"][0]
    assert ja("reset", {})["ok"] and ja("draft", {})["ok"]
    assert ja("state")["calib"]["offsets"] == old["offsets"]
    assert ja("reset", {})["ok"] and op("profile")["mapping"] == m
    images = {}
    for pose in ("home", "zero", "live"):
        with urllib.request.urlopen("http://localhost:8781/frame?pose=" + pose) as res:
            data = res.read()
            assert data.startswith(b"\xff\xd8") and len(data) > 2000
            images[pose] = len(data)
    assert len(set(images.values())) == 3
    results = {}
    for name, params in [
        ("bus", dict(rounds=30)),
        ("imu", dict(seconds=1)),
        ("tof", dict(seconds=2)),
        ("camera", dict(frames=24)),
    ]:
        try:
            result = op("test_" + name, **params)
            results[name] = {
                k: v
                for k, v in result.items()
                if k
                in (
                    "ok",
                    "rounds",
                    "rate_hz",
                    "accel_norm",
                    "problems",
                    "hz",
                    "valid_median",
                    "frames",
                    "size",
                    "fps",
                    "err_rate",
                )
            }
        except AssertionError as e:
            results[name] = {"error": str(e)}
    print(
        json.dumps(
            dict(
                backend=a["backend"],
                ids=ids,
                read_registers=len(regs),
                motion_refused=True,
                flash_refused=True,
                draft_roundtrip=True,
                renderer_bytes=images,
                tests=results,
            ),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
