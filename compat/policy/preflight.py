#!/usr/bin/env python3
"""Evaluate a shadow recording. Does not open a device or import any hardware module."""

import argparse
import csv
import json
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path

PASS, WARN, FAIL, NT = "PASS", "WARN", "FAIL", "NOT_TESTED"
N = 15
TAU = math.tau


def verdict(ok):
    return PASS if ok else FAIL


def distribution(xs):
    xs = sorted(xs)
    if not xs:
        return None
    return {
        k: round(x, 5)
        for k, x in zip(
            ("mean", "p50", "p95", "p99", "max", "min"),
            [
                statistics.fmean(xs),
                *(xs[math.ceil(p * len(xs)) - 1] for p in (0.50, 0.95, 0.99)),
                xs[-1],
                xs[0],
            ],
        )
    }


def invalid_number(value):
    raise ValueError(f"non-finite JSON number: {value}")


def rows(path):
    with path.open() as f:
        for line in f:
            yield json.loads(line, parse_constant=invalid_number)


def diff(a, b):
    return ((a - b + 2**31) % 2**32) - 2**31


def angle(a, b):
    dot = sum(x * y for x, y in zip(a, b)) / (math.hypot(*a) * math.hypot(*b))
    return math.degrees(math.acos(min(1, max(-1, dot))))


def joints(meta):
    m = meta["map"]
    for i, r in enumerate(meta["regs"] or []):

        def word(j, r=r):
            return r[j] + 256 * r[j + 1]

        q = (word(56) - 2048 - m["offset"][i]) * m["sign"][i] * TAU / 4096
        lo, hi = meta["author_limits"][i]
        wanted = {
            "kp": m["kp"][i],
            "kd": m["kd"],
            "limit": round(m["limit_ma"] / m["ma_per_count"]),
            "speed": 250,
            "reg48": 1000,
        }
        actual = {
            "kp": r[50],
            "kd": r[51],
            "limit": word(44),
            "speed": word(46),
            "reg48": word(48),
        }
        yield {
            "id": r[5],
            "joint": m["joint"][i],
            "cad": m["cad"][i],
            "firmware": r[:2],
            "model": word(3),
            "baud": r[6],
            "level": r[8],
            "mode": r[33],
            "bounds": [word(9), word(11)],
            "accel": r[41],
            "lock": r[55],
            "torque": r[40],
            "queued": r[64],
            "status": r[65],
            "actual": actual,
            "expected": wanted,
            "diff": [k for k in wanted if wanted[k] != actual[k]],
            "center_candidate": 2048 + m["offset"][i],
            "sign_candidate": m["sign"][i],
            "measured": word(56),
            "rad_candidate": q,
            "home": meta["home"][i],
            "off_deg": math.degrees(q - meta["home"][i]),
            "within_author": lo <= q <= hi,
            "physical_limits": None,
            "calibration": NT,
        }


def evaluate(path, csv_out=None):
    failure = path / "failure.json"
    if failure.exists() and not (path / "meta.json").exists():
        fault = json.loads(failure.read_text())
        stage = fault["stage"]
        return {
            "failure": fault,
            "checks": {stage: FAIL},
            "conclusions": {
                "runtime": FAIL if stage == "onnx" else NT,
                "startup": FAIL,
                "motion": FAIL,
            },
        }
    meta = json.loads((path / "meta.json").read_text())
    done = path / "done.json"
    summary = json.loads(done.read_text()) if done.exists() else {}
    live = meta["mode"] in ("sync", "async")
    fast = meta["mode"] == "async"
    period = 10000 if fast else 20000
    m = meta["map"]
    js = list(joints(meta))
    checks = {}
    stats = defaultdict(list)
    labels = Counter()
    errors = Counter()
    raw = iter(rows(path / "samples.jsonl"))
    outputs = iter(rows(path / "trace.jsonl"))
    writer = csv.writer(csv_out) if csv_out else None
    if writer:
        writer.writerow(
            [
                "i",
                "seq",
                "label",
                "gx",
                "gy",
                "gz",
                "io_us",
                "ort_us",
                "end_to_end_us",
                "clamped",
                "max_delta_rad",
            ]
        )
    prev = first = first_action = last_action = None
    periodic_policy = live or meta["mode"] == "paced"
    pack = []
    previous_raw = [0] * 14
    frames = count = 0
    for count, s in enumerate(raw, 1):
        first = first or s
        duration = (s["finish_ns"] - s["start_ns"]) / 1000
        late = (
            s["late_ns"] / 1000
            if fast
            else (s["start_ns"] - first["start_ns"]) / 1000 - (count - 1) * period
        )
        stats["io_us"].append(duration)
        stats["start_late_us"].append(late)
        errors["io_deadline"] += late + duration > period
        errors["written"] += s["written"] != 0
        errors["mask"] += s["updated"] != 32767 or (
            fast and (s["ticket"] != count or s["slow_mask"].bit_count() != 2)
        )
        errors["servo"] += any(s["status"]) or any(s["queued"])
        errors["battery"] += min(s["voltage"]) < 66 or max(s["voltage"]) > 84
        stats["max_servo_C"].append(max(s["temp"]))
        volts = sum(s["voltage"]) / 150
        stats["mean_voltage_V"].append(volts)
        if live and (count - 1) % (100 if fast else 50) == 0 and len(pack) < 3:
            pack.append(volts)
        stats["servo_span_us"].append(diff(s["fast"][-1], s["fast"][0]))
        stats["slow_age_us"].append(max(diff(s["fast"][-1], v) for v in s["slow"]))
        stats["accel_norm"].append(math.hypot(*s["accel"]))
        stats["accel_z"].append(s["accel"][2])
        stats["pdb_gravity_norm"].append(math.hypot(*s["gravity"]))
        stats["gyro_norm"].append(math.hypot(*s["gyro"]))
        stats["bias_residual"].append(math.dist(s["gyro"], s["bias"]))
        stats["quat_norm"].append(math.hypot(*s["q"]))
        if prev:
            errors["sequence"] += diff(s["seq"], prev["seq"]) != 1 or any(
                diff(a, b) <= 0 for a, b in zip(s["imu_seq"], prev["imu_seq"])
            )
            errors["encoder_wrap"] += any(
                abs(a - b) > 2048 for a, b in zip(s["pos"], prev["pos"])
            )
            stats["io_jitter_abs_us"].append(
                abs((s["start_ns"] - prev["start_ns"]) / 1000 - period)
            )
        prev = s
        # Estimate reception relative to grant. PDB grant is after the request.
        # Use exchange start as a conservative lower bound for grant time.
        for name, t in zip(("axis", "fusion"), s["published"]):
            stats[name + "_age_bound_us"].append(duration - diff(t, s["granted"]))
        if (s["ticket"] and s["tick"] % 2) or count <= (48 if s["ticket"] else 24):
            continue
        row = next(outputs, None)
        if row is None:
            errors["missing_trace"] += 1
            continue
        frames += 1
        errors["trace"] += row["seq"] != s["seq"] or row["i"] != frames - 1
        labels[row["label"]] += 1
        g = row["gravity"]
        axes = {"x": 0, "y": 1, "z": 2}
        mounted = [
            (-1 if "-" in axis else 1) * s["gravity"][axes[axis[-1]]]
            for axis in m["axes"].split(",")
        ]
        stats["gravity_diff_deg"].append(angle(g, [-x for x in mounted]))
        stats["inclination_deg"].append(angle(g, [0, 0, -1]))
        for name, x in zip("xyz", g):
            stats["gravity_" + name].append(x)
        errors["imu"] += not row["ready"] or abs(math.hypot(*g) - 1) > 0.001
        errors["safety"] += row["fallen"] or row["hot"] or row["predicted"]
        errors["shape"] += any(
            len(row[k]) != n or not all(map(math.isfinite, row[k]))
            for k, n in (("obs", 61), ("raw", 14), ("virtual", 15))
        )
        errors["history"] += row["obs"][34:48] != previous_raw
        previous_raw = row["raw"]
        stats["max_abs_raw"].append(max(map(abs, row["raw"])))
        errors["clipped"] += row["limited"]
        delta = max(abs(v) for j, v in enumerate(row["delta"]) if j != 9)
        stats["initial_delta_rad" if frames == 1 else "step_delta_rad"].append(delta)
        errors["rate"] += delta > 250 * 0.732 * TAU / 60 * 0.02
        for j, (q, bounds) in enumerate(zip(row["virtual"], meta["author_limits"])):
            errors["unsafe_target"] += not bounds[0] <= q <= bounds[1]
            q2 = m["sign"][j] * (row["counts"][j] - 2048 - m["offset"][j]) * TAU / 4096
            errors["round_trip"] += abs(q - q2) > math.pi / 4096 + 1e-9
        for key, t in zip(("obs_us", "ort_us", "action_us"), row["stage_ns"]):
            stats[key].append(t / 1000)
        if periodic_policy:
            end = row["end_ns"]
            first_action = first_action or end
            last_action = end
            stats["due_to_end_us"].append((end - row["due_ns"]) / 1000)
            errors["policy_deadline"] += end - row["due_ns"] > 20000000
        if live:
            end = row["end_ns"]
            stats["compute_us"].append((end - row["read_ns"]) / 1000)
            stats["end_to_end_us"].append((end - s["start_ns"]) / 1000)
            stats["completion_age_us"].append((row["read_ns"] - s["finish_ns"]) / 1000)
            stats["oldest_servo_age_bound_us"].append(
                (end - s["start_ns"]) / 1000 - (0 if s.get("direct") else diff(s["fast"][0], s["granted"]))
            )
        if writer:
            writer.writerow(
                [
                    row["i"],
                    s["seq"],
                    row["label"],
                    *g,
                    duration,
                    row["stage_ns"][1] / 1000,
                    (row["end_ns"] - s["start_ns"]) / 1000 if live else "",
                    row["limited"],
                    delta,
                ]
            )
    complete = (
        bool(summary)
        and frames == meta["frames"]
        and not errors["missing_trace"]
        and next(outputs, None) is None
    )
    checks["completed"] = verdict(complete)
    checks["imu_math"] = (
        verdict(
            bool(frames) and not errors["imu"] and max(stats["gravity_diff_deg"]) < 5
        )
        if frames
        else NT
    )
    checks["obs61"] = (
        verdict(not (errors["shape"] or errors["history"] or errors["trace"]))
        if frames
        else NT
    )
    checks["onnx"] = verdict(bool(frames) and not errors["shape"]) if frames else NT
    checks["virtual_conversion"] = (
        verdict(not (errors["unsafe_target"] or errors["round_trip"])) if frames else NT
    )
    checks["virtual_excursions"] = (
        (WARN if errors["clipped"] or errors["rate"] else PASS) if frames else NT
    )
    checks["safety_monitor"] = verdict(not errors["safety"]) if frames else NT
    checks["mapping_table"] = verdict(len(set(m["id"])) == len(set(m["joint"])) == 15)
    checks.update(
        dict.fromkeys(
            [
                "physical_id",
                "physical_zero",
                "physical_direction",
                "physical_limits",
                "dynamic_imu",
                "current_scale",
                "loaded_dynamics",
                "real_writes",
                "homing",
                "closed_loop",
            ],
            NT,
        )
    )
    if live:
        checks.update(
            pdb_info=PASS,
            handover=PASS if summary else NT,
            firmware_binary=NT,
            virtual_mask_and_write_feedback=verdict(
                meta["virtual_mask"] == 0x7DFF and not errors["written"]
            )
            if count
            else NT,
            author_battery=verdict(5.9 <= statistics.median(pack) <= 8.5)
            if len(pack) == 3
            else NT,
            torque_off=PASS
            if summary.get("final_torque_all_zero")
            and all(j["torque"] == 0 for j in js)
            else NT,
            readonly_frames=verdict(count > 0 and not errors["written"]),
            discovery=verdict(
                [j["id"] for j in js] == m["id"]
                and all(j["model"] == 0x1F0A for j in js)
            ),
            gateway_mode=verdict(
                all(
                    j["mode"] == 0 and j["baud"] == int(bool(prev and prev.get("direct")))
                    and j["bounds"] == [0, 4095]
                    and j["lock"] == 1
                    for j in js
                )
            ),
            stock_bus=verdict(
                all(j["baud"] == 1 for j in js) and m["id"] == list(range(1, 16))
            ),
            actuator_ram=verdict(not any(j["diff"] for j in js)),
            home_100deg=verdict(all(abs(j["off_deg"]) <= 100 for j in js)),
            author_pose=verdict(
                all(j["within_author"] for j in js) and not errors["encoder_wrap"]
            ),
            supply=verdict(count and not errors["battery"]),
            protection=verdict(
                count and not errors["servo"] and max(stats["max_servo_C"]) < 70
            ),
            imu_mount=NT,
            static_accel=verdict(
                count and abs(statistics.mean(stats["accel_norm"]) - 9.80665) < 0.98
            ),
            freshness=verdict(
                count
                and not errors["sequence"]
                and not errors["mask"]
                and max(stats["fusion_age_bound_us"]) < 20000
            ),
            io=verdict(complete and not errors["io_deadline"]),
        )
    if periodic_policy:
        checks["policy_50hz"] = verdict(complete and not errors["policy_deadline"])
    if not live:
        # No bus performance claim for a replay or a synthetic clock.
        for name in list(stats):
            if name.startswith(
                (
                    "io_",
                    "start_late",
                    "servo_span",
                    "slow_age",
                    "axis_age",
                    "fusion_age",
                )
            ):
                del stats[name]
    gates = [
        "completed",
        "onnx",
        "obs61",
        "home_100deg",
        "author_pose",
        "author_battery",
        "imu_math",
        "actuator_ram",
        "gateway_mode",
        "static_accel",
        "handover",
        "physical_id",
        "physical_zero",
        "physical_direction",
        "physical_limits",
        "imu_mount",
        "protection",
        "freshness",
        "safety_monitor",
        "supply",
        "io",
        "policy_50hz",
        "discovery",
        "torque_off",
        "readonly_frames",
        "mapping_table",
        "current_scale",
    ]

    def qualify(keys):
        states = [checks.get(k, NT) for k in keys]
        if not live:
            return NT
        return (
            FAIL if FAIL in states else PASS if all(x == PASS for x in states) else NT
        )

    report = {
        "mode": meta["mode"],
        "command": meta["script"],
        "io_count": count,
        "policy_count": frames,
        "labels": labels,
        "conclusions": {
            "runtime": checks["onnx"],
            "startup": qualify(gates),
            "motion": qualify(
                gates
                + [
                    "virtual_conversion",
                    "virtual_excursions",
                    "dynamic_imu",
                    "loaded_dynamics",
                    "homing",
                    "closed_loop",
                ]
            ),
        },
        "checks": checks,
        "errors": errors,
        "joints": js,
        "load_warmup_ms": meta["load_ns"] / 1e6,
        "resources": summary,
        "metrics": {k: distribution(v) for k, v in stats.items()},
    }
    if live and count > 1:
        report["io_hz"] = (count - 1) * 1e9 / (prev["start_ns"] - first["start_ns"])
    if periodic_policy and frames > 1:
        report["policy_hz"] = (frames - 1) * 1e9 / (last_action - first_action)
    if failure.exists():
        report["failure"] = json.loads(failure.read_text())
        if report["failure"].get("handover") == "unknown":
            checks["handover"] = FAIL
    return report


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run", type=Path)
    args = cli.parse_args()
    path = args.run
    if not path.is_dir():
        cli.error("missing run directory")
    try:
        with (path / "timeline.csv").open("w") as f:
            report = evaluate(path, f)
    except (
        ValueError,
        KeyError,
        IndexError,
        TypeError,
        OSError,
        ZeroDivisionError,
    ) as exc:
        report = {
            "conclusions": {"runtime": NT, "startup": NT, "motion": NT},
            "checks": {"recording": FAIL},
            "error": str(exc),
        }
    (path / "preflight.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n"
    )
    print(report["conclusions"])
    for status in (PASS, WARN, FAIL, NT):
        print(
            status,
            *(name for name, value in report["checks"].items() if value == status),
        )
    if FAIL in report["checks"].values() or report["conclusions"]["startup"] == FAIL:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
