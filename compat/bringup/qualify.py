#!/usr/bin/env python3
"""Evaluate dated r16 evidence. Offline, does not grant control."""

import argparse
import gzip
import json
import math
import statistics

import sys
from collections import Counter, defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "policy"))
from preflight import distribution, diff

PASS, FAIL, NT, BLOCK = "PASS", "FAIL", "NOT_TESTED", "BLOCKED"


def read(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def check(ok):
    return PASS if ok else FAIL


def gate(parts):
    return (
        FAIL
        if FAIL in parts.values()
        else PASS
        if all(x == PASS for x in parts.values())
        else BLOCK
    )


def resources(path):
    if not path.exists():
        return None
    v = [json.loads(line) for line in path.read_text().splitlines()]
    if len(v) < 2:
        return None
    seconds = v[-1]["t"] - v[0]["t"]
    return dict(
        seconds=seconds,
        mean_cores=(v[-1]["cpu"] - v[0]["cpu"]) / seconds,
        rss_peak_kib=max(a["rss_kib"] for a in v),
        peak_mC=max(a["temp_mC"] for a in v),
        hz=(v[-1]["loop"]["ticks"] - v[0]["loop"]["ticks"]) / seconds,
        misses=v[-1]["loop"]["missed"],
        healthy=all(a["healthy"] for a in v),
    )


def measure(file):
    stats = defaultdict(list)
    errors = Counter()
    prev = first = None
    count = valid = 0
    with (gzip.open if file.suffix == ".gz" else open)(file, "rt") as stream:
        info = json.loads(next(stream))
        for line in stream:
            r = json.loads(line)
            s = r["sample"]
            count += 1
            first = first or s
            dt = (s["finish_ns"] - s["start_ns"]) / 1000
            latency = (r["end_ns"] - s["start_ns"]) / 1000
            stats["transaction_us"].append(dt)
            stats["end_to_end_us"].append(latency)
            stats["first_servo_age_bound_us"].append(
                latency if s.get("direct") else latency - diff(s["fast"][0], s["granted"])
            )
            stats["fusion_age_bound_us"].append(
                latency - diff(s["published"][1], s["granted"])
            )
            if not s.get("direct"):
                stats["servo_span_us"].append(diff(s["fast"][-1], s["fast"][0]))
            stats["volts"].append(statistics.fmean(s["voltage"]) / 10)
            stats["servo_c"].append(max(s["temp"]))
            errors["nonzero_write"] += s["written"] != 0
            errors["invalid_feedback"] += (
                s["updated"] != 32767 or any(s["queued"]) or any(s["status"])
            )
            errors["overrun"] += latency > 20000
            if prev:
                distance = (s["start_ns"] - prev["start_ns"]) / 1000
                stats["interval_jitter_abs_us"].append(abs(distance - 20000))
                errors["clock_gap"] += distance >= 30000
                errors["seq"] += (
                    diff(s["seq"], prev["seq"]) != 1
                    or (s["request"] - prev["request"]) % 65536 != 1
                )
                errors["imu_frozen"] += any(
                    diff(a, b) <= 0 for a, b in zip(s["imu_seq"], prev["imu_seq"])
                )
            prev = s
            sh = r["shadow"]
            if sh:
                valid += 1
                errors["invalid_policy"] += (
                    not r["ready"]
                    or len(sh["obs"]) != 61
                    or len(sh["action"]) != 14
                    or not all(
                        map(math.isfinite, sh["obs"] + sh["action"] + sh["virtual"])
                    )
                )
                errors["limited"] += sh["limited"]
                stats["ort_us"].append(sh["stage_ns"][1] / 1000)
    seconds = (prev["start_ns"] - first["start_ns"]) / 1e9 if count > 1 else 0
    return info, dict(
        direct=bool(first and first.get("direct")),
        frames=count,
        inferences=valid,
        duration_s=seconds,
        hz=(count - 1) / seconds if seconds else 0,
        errors=errors,
        metrics={k: distribution(x) for k, x in stats.items()},
    )


def plan(info, m):
    rows = []
    for i, r in enumerate(info["registers"]):

        def word(n, r=r):
            return r[n] + 256 * r[n + 1]

        candidate = dict(
            kp=m["kp"][i],
            kd=m["kd"],
            speed=250,
            reg48=1000,
            limit_counts=round(m["limit_ma"] / m["ma_per_count"]),
        )
        actual = dict(
            kp=r[50], kd=r[51], speed=word(46), reg48=word(48), limit_counts=word(44)
        )
        q = (word(56) - 2048 - info["offsets"][i]) * info["signs"][i] * math.tau / 4096
        rows.append(
            dict(
                joint=info["names"][i],
                id=r[5],
                model=word(3),
                firmware=r[:2],
                mode=r[33],
                baud=r[6],
                unload=r[19],
                status=r[65],
                eeprom_limit=word(28),
                acceleration=r[41],
                lock=r[55],
                torque=r[40],
                bounds=[word(9), word(11)],
                raw=word(56),
                candidate_home_error_deg=math.degrees(q - info["home"][i]),
                expected=candidate,
                actual=actual,
                differences=[k for k in actual if actual[k] != candidate[k]],
            )
        )
    return rows


def evaluate(directory, profile=None):
    board = read(directory / "board.json", {})
    live_board = read(directory / "live-board.json", board)
    ui = read(directory / "workbench.json", {})
    live_ui = read(directory / "live-workbench.json", ui)
    proof = read(directory / "evidence.json", {})
    sim = read(directory / "simulation.json", {})
    bundle = read(directory / "compare.json", {}).get("models", {})
    A = {
        "five_models": check(len(board["console"]["models"]) == 5) if board else NT,
        "arm64_numeric": check(
            len(bundle) == 5
            and all(v["frames"] > 0 and v["max_abs"] < 2e-5 for v in bundle.values())
        )
        if bundle
        else NT,
    }
    capture = directory / "robotd.jsonl.gz"
    if not capture.exists():
        capture = directory / "robotd.jsonl"
    B = {
        k: NT
        for k in (
            "identified",
            "torque_off",
            "fresh",
            "read_only",
            "handover",
            "conversion",
        )
    }
    C = {
        k: NT
        for k in (
            "full_daemon",
            "live_ipc",
            "live_workbench",
            "live_console",
            "50hz",
            "soak",
            "clean_exit",
        )
    }
    D = {
        "draft_backup_restore": check(ui.get("draft_roundtrip") and sim.get("restore"))
        if ui.get("draft_roundtrip") and sim
        else NT,
        "mapping": check(
            len(set(ui["ids"])) == 15
            and ui["read_registers"] == 15
            and sim.get("mapping")
        )
        if ui.get("draft_roundtrip") and sim
        else NT,
        "reference": check(len(ui["renderer_bytes"]) == 3)
        if ui.get("renderer_bytes")
        else NT,
        "motion_block": check(
            ui.get("motion_refused")
            and ui.get("flash_refused")
            and board.get("notification_blocked")
        )
        if ui
        else NT,
        "mock_calibration": check(sim.get("eeprom_rollback") and sim.get("pty"))
        if sim
        else NT,
    }
    E = {
        k: NT
        for k in (
            "physical_mapping",
            "direction",
            "zero",
            "physical_limits",
            "imu_static",
            "imu_dynamic",
            "current_scale",
            "actuator_protection",
            "loaded_loop",
            "site",
            "permission",
            "parameters",
            "home",
        )
    }
    details = {}
    if capture.exists():
        info, results = measure(capture)
        if info.get("source") != "physical" and not (
            proof.get("source") == "physical" and "source" not in info
        ):
            raise ValueError(
                "use only recorded physical robotd input for Gateway assessment"
            )
        m = profile["mapping"] if profile else read(directory / "mapping.json")
        if any(
            m[a] != info[b]
            for a, b in (("id", "ids"), ("sign", "signs"), ("offset", "offsets"))
        ):
            raise ValueError("profile does not match recorded mapping")
        js = plan(info, m)
        err = results["errors"]
        unknown = (directory / "fault.log").exists() and "handover unknown" in (
            directory / "fault.log"
        ).read_text()
        B.update(
            identified=check(
                len(js) == 15
                and all(
                    j["model"] == 0x1F0A
                    and j["id"] == m["id"][i]
                    and j["baud"] == int(results["direct"]) and j["mode"] == 0
                    and j["bounds"] == [0, 4095]
                    for i, j in enumerate(js)
                )
            ),
            torque_off=check(
                info["torque_checked_off"] and all(not j["torque"] for j in js)
            ),
            read_only=check(
                results["frames"] > 0
                and not err["nonzero_write"]
                and not info["configuration_written"]
            ),
            fresh=check(
                results["frames"] > 1
                and not (err["seq"] or err["imu_frozen"] or err["invalid_feedback"])
            ),
            handover=FAIL if unknown else PASS if proof.get("final_torque_off") else NT,
            conversion=check(results["inferences"] > 0 and not err["invalid_policy"]),
        )
        C.update(
            full_daemon=check(results["inferences"] > 0),
            live_ipc=check(bool(resources(directory / "monitor.log"))),
            **{
                "50hz": check(
                    abs(results["hz"] - 50) < 0.5
                    and not err["clock_gap"]
                    and not err["overrun"]
                ),
                "soak": check(results["duration_s"] >= 600 and not unknown),
                "clean_exit": FAIL
                if unknown
                else check(proof.get("clean_exit") and proof.get("final_torque_off"))
                if proof
                else NT,
            },
        )
        if live_board.get("backend") == "gateway-read-only":
            C["live_console"] = check(
                live_board["console"]["servos"] == 15
                and live_board["console"]["backend"] == "gateway-read-only"
            )
        if live_ui.get("backend") == "gateway-read-only":
            C["live_workbench"] = check(
                live_ui["read_registers"] == 15
                and live_ui["policy"] == "read_only"
                and live_ui["age"] < 0.5
            )
        E.update(
            parameters=check(not any(j["differences"] for j in js)),
            home=check(all(abs(j["candidate_home_error_deg"]) <= 100 for j in js)),
        )
        details.update(run=results, register_plan_only=js)
        imu = read(directory / "imu.json", {})
        if imu and (
            abs(imu["raw_norm"] - 9.80665) > 0.98 or imu["angle_to_sflp_deg"] > 5
        ):
            E["imu_static"] = FAIL
        if (
            profile
            and profile["state"] == "verified"
            and profile.get("evidence")
            and all(profile["physical_limits"])
        ):
            for key in ("physical_mapping", "direction", "zero", "physical_limits"):
                E[key] = PASS
            for k in (
                "imu_static",
                "imu_dynamic",
                "current_scale",
                "actuator_protection",
                "loaded_loop",
                "site",
                "permission",
            ):
                record = proof.get("motion", {}).get(k, {})
                if (
                    record.get("revision") == profile["revision"]
                    and record.get("reference")
                    and record.get("operator")
                ):
                    E[k] = check(record.get("verified") is True)
    for name in ("second", "third"):
        path = directory / name / "robotd.jsonl.gz"
        if path.exists():
            _, details[name] = measure(path)
            fault = (path.parent / "fault.log").read_text()
            if "handover unknown" in fault:
                B["handover"] = FAIL
                C["clean_exit"] = FAIL
    C["gateway"] = gate(B)
    E.update(readonly_startup=gate(C), calibration_tools=gate(D), models=gate(A))
    levels = dict(A=A, B=B, C=C, D=D, E=E)
    return dict(
        verdict={k: gate(v) for k, v in levels.items()},
        checks=levels,
        **details,
        resources=resources(directory / "monitor.log"),
        replay=resources(directory / "replay.jsonl"),
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("evidence", type=Path)
    cli.add_argument("--profile", type=Path)
    args = cli.parse_args()
    report = evaluate(args.evidence, read(args.profile) if args.profile else None)
    (args.evidence / "qualification.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n"
    )
    print(report["verdict"])
    for name, group in report["checks"].items():
        print(name, group)
    sys.exit(0 if report["verdict"]["E"] == PASS else 1)
