"""Build immutable robotd and policy-shadow views of one calibration revision."""

import argparse
import csv
import hashlib
import json
import math
import subprocess
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CURRENT = ROOT / "current"
PROFILES = ROOT / "profiles"
DRAFT = ROOT / "draft"


def read(path=CURRENT):
    return json.loads((path / "profile.json").read_text())


def select(link, rev):
    path = PROFILES / rev
    if not rev.isdecimal() or not path.is_dir():
        raise ValueError("unknown revision")
    data = read(path)
    if data.get("source") == "replay" and link != preview(True):
        raise ValueError("cannot apply a replay draft")
    if link == DRAFT and data["state"] != "draft":
        raise ValueError("not a draft")
    if link == CURRENT and data["state"] == "draft":
        raise ValueError("draft is preview only")
    tmp = ROOT / (".select-" + str(time.time_ns()))
    tmp.symlink_to(path.relative_to(ROOT))
    tmp.replace(link)
    with (ROOT / "history.jsonl").open("a") as history:
        history.write(
            json.dumps(dict(link=link.name, revision=rev, at=time.time_ns())) + "\n"
        )
    subprocess.run(["sync", "-f", str(ROOT)], check=True)
    return data


def generate(profile, link):
    m = profile["mapping"]
    source = tomllib.loads((ROOT / "mapping.toml").read_text())
    if (
        sorted(m["id"]) != sorted(source["id"])
        or m["joint"] != source["joint"]
        or m["cad"] != source["cad"]
    ):
        raise ValueError("expected 15 distinct installed IDs and original joint order")
    if (
        len(m["sign"]) != 15
        or any(x not in (-1, 1) for x in m["sign"])
        or len(m["offset"]) != 15
        or any(type(x) != int or abs(x) > 2048 for x in m["offset"])
    ):
        raise ValueError("invalid signs or single-turn offset")
    rev = str(time.time_ns())
    path = PROFILES / rev
    path.mkdir(parents=True)
    profile["revision"] = rev

    def fmt(v):
        return json.dumps(v, ensure_ascii=False, allow_nan=False)

    (path / "mapping.toml").write_text(
        "".join(f"{k} = {fmt(v)}\n" for k, v in m.items())
    )
    robot = ROOT / "policies"
    walk = (
        (ROOT / "walk-hd1910.toml")
        .read_text()
        .replace("/home/orangepi/robot/policies", str(robot))
    )
    kp = ", ".join(f"{name} = {v}" for name, v in zip(m["joint"], m["kp"], strict=True))
    cfg = (
        f"""[bus]
port = "/dev/pdb-uart7"
servo = "feetech_hls"
joint_ids = {fmt(m["id"])}
joint_signs = {fmt(m["sign"])}
joint_offsets = {fmt(m["offset"])}
imu = true
imu_axes = {fmt(m["axes"])}
imu_median = {fmt(m["median"])}
position_kp = 8
position_kp_head = 5
position_kp_neck_pitch = 10
position_kp_knees = 10
joint_kp_overrides = {{ {kp} }}
position_kd = {m["kd"]}
hd1910_servo_profile = true
hd1910_local_goal = true
current_limit_ma = {m["limit_ma"]}
current_ma_per_count = {m["ma_per_count"]}
mouth_torque = false
mouth_wake = true
[thermal]
walk_max_c = 70.0
rest_c = 0.0
resume_c = 45.0
rest_min_s = 30.0
rest_head_c = 0.0
deep_sit = true
[battery]
cells = [2]
max_volts = 8.4
[audio]
enabled = false
greet = false
"""
        + walk
    )
    tomllib.loads(cfg)
    (path / "robotd.toml").write_text(cfg)
    profile["config_sha256"] = hashlib.sha256(cfg.encode()).hexdigest()
    (path / "profile.json").write_text(fmt(profile) + "\n")
    return select(link, rev)


def initialize():
    if CURRENT.exists():
        return read()
    m = tomllib.loads((ROOT / "mapping.toml").read_text())
    model = json.loads((ROOT / "model.json").read_text())
    return generate(
        dict(
            state="candidate",
            mapping=m,
            model=model,
            confidence="unverified",
            evidence={},
            physical_limits=[None] * 15,
        ),
        CURRENT,
    )


def preview(replay):
    return ROOT / "draft-replay" if replay else DRAFT


def draft(ids, signs, offsets, base, replay=False):
    profile = read()
    if profile["revision"] != base:
        raise ValueError("stale base, reload")
    profile["mapping"].update(id=ids, sign=signs, offset=offsets)
    profile.update(
        state="draft",
        source="replay" if replay else "physical",
        confidence="unverified",
        base=base,
        evidence={},
        physical_limits=[None] * 15,
    )
    return generate(profile, preview(replay))


def measured(path):
    """Import hand measurements for read-only/Shadow use, without motion approval."""
    profile = read()
    m = profile["mapping"]
    with path.open() as file:
        rows = list(csv.DictReader(file))
    limits = []
    for j, (name, row) in enumerate(zip(m["joint"], rows, strict=True)):
        zero = int(row["zero"])
        sign = int(row["sign"])
        if (
            row["joint"] != name
            or int(row["id"]) != m["id"][j]
            or sign * int(row["delta"]) < 20
        ):
            raise ValueError(name)
        ends = [int(row[k]) for k in ("negative", "positive")]
        lo, hi = [(v - zero) * sign * math.tau / 4096 for v in ends]
        if not (
            0 <= min(ends) <= zero <= max(ends) <= 4095
            and lo < hi
            and lo <= profile["model"]["home"][j] <= hi
        ):
            raise ValueError(name)
        m["sign"][j] = sign
        m["offset"][j] = zero - 2048
        limits.append([lo, hi])
    profile.update(
        state="measured",
        source="physical",
        confidence="manual",
        evidence={"joints": rows},
        physical_limits=limits,
    )
    return generate(profile, CURRENT)


def verify(rev, record):
    data = read(DRAFT)
    if (
        data.get("source") != "physical"
        or data["revision"] != rev
        or data["base"] != read()["revision"]
    ):
        raise ValueError("stale draft")
    # Manual measurement record; nothing here grants movement permission.
    if (
        not record.get("operator")
        or not record.get("date")
        or record.get("draft") != rev
    ):
        raise ValueError("need dated, signed record tied to draft")
    limits = []
    for j, name in enumerate(data["mapping"]["joint"]):
        r = record["joints"][name]
        if r["id"] != data["mapping"]["id"][j] or not all(
            r.get(k) is True
            for k in (
                "id_checked",
                "direction_checked",
                "zero_checked",
                "limits_checked",
            )
        ):
            raise ValueError(name)
        lo, hi = r["limit_rad"]
        if not all(map(math.isfinite, [lo, hi])) or not (
            lo < hi and lo <= data["model"]["home"][j] <= hi
        ):
            raise ValueError(name)
        limits.append([lo, hi])
    data.update(
        state="verified", confidence="manual", evidence=record, physical_limits=limits
    )
    return generate(data, CURRENT)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument(
        "action",
        choices=["init", "show", "restore", "restore-draft", "verify", "measured"],
    )
    cli.add_argument("revision", nargs="?")
    cli.add_argument("record", type=Path, nargs="?")
    args = cli.parse_args()
    if args.action == "init":
        result = initialize()
    elif args.action == "show":
        result = read()
    elif args.action == "measured":
        result = measured(Path(args.revision))
    elif args.action == "verify":
        result = verify(args.revision, json.loads(args.record.read_text()))
    else:
        result = select(
            DRAFT if args.action == "restore-draft" else CURRENT, args.revision
        )
    print(json.dumps(result, ensure_ascii=False))
