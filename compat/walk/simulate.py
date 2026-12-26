"""Drive the author's HD-1910 MuJoCo scene from the r16 Rust policy at 50 Hz."""

import argparse
import csv
import json
import lzma
import math
import subprocess
import sys
import tomllib
from collections import deque
from pathlib import Path

import mujoco as mj
import numpy as np
import walk

root = Path(__file__).resolve().parents[2]
src = root / "build/policy-r16"
work = root / "compat/policy/build"
out = root / "build/walk/simulation"
sys.path[:0] = [str(src / "training/bam"), str(out / "bam")]
import sim_hl2915 as plant
import sim_walk as sw

speed_unit = 0.732 * math.tau / 60
unit = math.tau / 4096
with (root / "docs/measurements/direct/joints.csv").open() as f:
    records = {r["joint"]: r for r in csv.DictReader(f)}
rows = [records[n] for n in sw.POLICY_JOINTS]
ids = np.array([int(r["id"]) - 10 for r in rows])
zero = np.array([int(r["zero"]) for r in rows])
sign = np.array([int(r["sign"]) for r in rows])
bounds = np.array([sorted([int(r["positive"]), int(r["negative"])]) for r in rows]).T
active = np.arange(15) != 9
calibration = tomllib.loads((work / "mapping.toml").read_text())
for i, name in enumerate(calibration["joint"]):
    row = records[name]
    if (int(row["id"]), int(row["sign"]), int(row["zero"])) != (
        calibration["id"][i],
        calibration["sign"][i],
        2048 + calibration["offset"][i],
    ):
        raise ValueError(f"mapping.toml differs from measured {name}")


# Quantize to the same register-44 command used by the r16 controller.
ma_per_count = calibration["ma_per_count"]
default_current = round(calibration["limit_ma"] / ma_per_count) * ma_per_count / 1000


def rear_load(m, d, weight):
    """Point load 65 mm behind the trunk origin, representing the external board."""
    b = m.body("trunk_base").id
    old = m.body_mass[b]
    p = m.body_ipos[b].copy()
    offset = np.array([-0.065, 0.0, 0.0]) - p
    m.body_ipos[b] += offset * weight / (old + weight)
    inertia = m.body_iquat[b].copy()
    rot = np.empty(9)
    mj.mju_quat2Mat(rot, inertia)
    rot = rot.reshape(3, 3)
    orig = rot @ np.diag(m.body_inertia[b]) @ rot.T
    new = orig + old * weight / (old + weight) * (
        np.dot(offset, offset) * np.eye(3) - np.outer(offset, offset)
    )
    eig, vec = np.linalg.eigh(new)
    if np.linalg.det(vec) < 0:
        vec[:, 2] *= -1
    mj.mju_mat2Quat(m.body_iquat[b], vec.flatten())
    m.body_inertia[b] = eig
    m.body_mass[b] += weight
    mj.mj_setConst(m, d)


def run(
    mode="full",
    motor="m6",
    vx=0.12,
    delay=12,
    start="STAND",
    ramp=100,
    scene="scene",
    play=1.0,
    current=default_current,
    kp=0,
    actuator_scale=1.0,
    dt=0.002,
    duration=3.0,
    hold=False,
    sit=False,
    vy=0.0,
    yaw=0.0,
    rear_g=0.0,
    shin_mm=0.0,
    speed_lag=0,
    sit_neck=0.0,
    landing=False,
    park=False,
    rise_neck=None,
    staged=None,
    rise_from=None,
    entry="sit",
    vin=7.4,
):
    path = src / "hardware/rev-a/mjcf-hd1910" / f"{scene}.xml"
    halves = np.radians(np.full(14, play)) if play else None
    m, d = plant.load_scene(str(path), motor == "m6", dt, backlash=halves)
    if rear_g:
        rear_load(m, d, rear_g / 1000)
    # The source scene leaves the knee servo and printed thigh plates
    # visual-only. Sweep the effective lower-link support in seated trials.
    if shin_mm:
        for name in ("leg", "leg_2"):
            mask = (m.geom_bodyid == m.body(name).id) & (m.geom_contype == 1)
            m.geom_margin[mask] = shin_mm * 0.001
    names = sw.POLICY_JOINTS

    def joint_indices(prefix="", suffix=""):
        joints = [m.joint(prefix + n + suffix).id for n in names]
        return m.jnt_qposadr[joints], m.jnt_dofadr[joints]

    qa, va = joint_indices()
    if play:
        bq, bv = joint_indices("passive_", "_backlash")
    aids = [m.actuator(n).id for n in names]
    trunk = m.site("imu").bodyid[0]
    feet = [m.site(s + "_foot").bodyid[0] for s in ("left", "right")]
    if motor == "m6":
        from bam.model import load_model
        from bam.mujoco import MujocoController

        bam = load_model(str(src / "training/bam/params/hd1910/1910_m6.json"))
        act = bam.actuator
        act.vin = vin
        # r16 writes GOAL_SPEED=250. Use its speed scale for the internal target.
        bam.max_velocity.value = 250 * speed_unit
        ctrl = MujocoController(bam, names, m, d)
        control = act.compute_control

        def capped(target, q, dq, step):
            v = control(target, q + d.qpos[bq] if play else q, dq, step)
            emf = bam.kt.value * dq
            span = bam.R.value * current
            return np.clip(
                np.clip(v, emf - span, emf + span),
                -act.vin * act.max_pwm,
                act.vin * act.max_pwm,
            )

        act.compute_control = capped
    mj.mj_resetDataKeyframe(m, d, m.key(start).id)
    if staged or rise_from:
        if sit or hold or (staged and (mode != "full" or rise_from)):
            raise ValueError("choose one seated entry")
        ramp = 0
        source = staged or rise_from
        if str(source).endswith(".xz"):
            with lzma.open(source, "rt") as f:
                frames = list(map(json.loads, f))
            phase = "plant_left" if staged else "rise"
            frames = frames[
                next(i for i, v in enumerate(frames) if v["policy"] == phase) :
            ]
            sample = frames[0]["details"]
            gx, gy, gz = sample["gravity"]
            pose = {
                "joints": sample["q"],
                "pitch": math.degrees(math.asin(gx)),
                "roll": math.degrees(math.atan2(-gy, -gz)),
            }
        else:
            pose = json.loads(Path(source).read_text())
        d.qpos[qa] = np.array(pose["joints"])[active]
        p, r = np.radians([pose["pitch"], pose["roll"]]) / 2
        d.qpos[3:7] = [
            np.cos(p) * np.cos(r),
            np.cos(p) * np.sin(r),
            np.sin(p) * np.cos(r),
            -np.sin(p) * np.sin(r),
        ]
        d.qpos[2] = 0.35
        mj.mj_forward(m, d)
        zmin = min(
            mj.mj_geomDistance(m, d, m.geom("floor").id, i, 1.0, None)
            for i in range(m.ngeom)
            if m.geom_bodyid[i] and m.geom_contype[i]
        )
        d.qpos[2] -= zmin - 0.001
    mj.mj_forward(m, d)
    substeps = round(0.02 / dt)
    load_bodies = feet + [m.body(name).id for name in ("leg", "leg_2")]
    wrench = np.empty(6)
    lag = round(delay / 1000 / dt)
    queue = deque([d.qpos[qa].copy()] * (lag + 1), maxlen=lag + 1)
    states = []
    velocities = deque([np.zeros(14)] * (speed_lag + 1), maxlen=speed_lag + 1)
    lowering = False
    landed = False
    rise_tick = 100 + round(duration * 50)
    if rise_from:
        rise_tick = (
            0 if entry in ("boot", "recover", "replay") else round(duration * 50)
        )
        if entry == "replay" and not str(rise_from).endswith(".xz"):
            raise ValueError("replay needs a control trace")
    executable = work / "release/policy-shadow"
    with subprocess.Popen(
        [executable, "simulate", mode, str(ramp)],
        cwd=work,
        text=True,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
    ) as proc:
        try:
            steps = ramp + (200 if staged else 0) + round((6 + duration) * 50)
            if rise_from and entry == "replay":
                steps = min(steps, len(frames))
            for tick in range(steps):
                t = (tick - ramp) / 50
                moving = (
                    not (hold or sit or rise_from or staged) and 2 <= t < 2 + duration
                )
                cmd = (vx, vy, yaw) if moving else (0.0, 0.0, 0.0)
                mj.mj_forward(m, d)
                gravity = -d.xmat[trunk].reshape(3, 3)[2]
                q = d.qpos[qa] + (d.qpos[bq] if play else 0.0)
                v = d.qvel[va] + (d.qvel[bv] if play else 0.0)
                velocities.append(v)
                raw = np.full(15, 2048)
                speed = np.zeros(15, dtype=int)
                raw[ids] = np.rint(zero + q * sign / unit)
                if staged or rise_from:
                    raw[14] = round(2048 - pose["joints"][9] / unit)
                speed[ids] = np.rint(velocities[0] * sign / speed_unit)
                neck = sit_neck
                if landing and sit and 100 <= tick - ramp < rise_tick:
                    # The CLI observes every other 50 Hz frame.
                    if tick % 2 == 0:
                        pitch = np.degrees(np.arcsin(gravity[0]))
                        joints = np.insert(q, 9, 0.0)
                        if lowering and walk.folded(pitch, joints):
                            lowering, landed = False, True
                        elif not landed and walk.folding(pitch, joints):
                            lowering = True
                    if landed:
                        neck = walk.SEATED_NECK
                    elif lowering:
                        neck = walk.LANDING_NECK
                if rise_neck is not None and tick - ramp >= rise_tick:
                    neck = rise_neck
                inputs = {
                    "staged": bool(staged),
                    "neck": math.radians(neck) if sit else 0.0,
                    "pos": raw.tolist(),
                    "speed": speed.tolist(),
                    "gravity": gravity.tolist(),
                    "gyro": d.sensor("imu_ang_vel").data.tolist(),
                    "quat": d.xquat[trunk].tolist(),
                    "vx": cmd[0],
                    "vy": cmd[1],
                    "yaw": cmd[2],
                    "hold": hold,
                    "sit_toggle": sit
                    and (tick - ramp == 100 or (not park and tick - ramp == rise_tick)),
                    "park": park and sit and tick - ramp == rise_tick,
                }
                if rise_from:
                    inputs.update(
                        neck=math.radians(neck),
                        seated_start=tick == 0
                        and entry in ("sit", "restored", "standup"),
                        steady=entry in ("sit", "standup"),
                        boot=tick == 0 and entry == "boot",
                        recover=tick == 0 and entry == "recover",
                        stand_up=tick == rise_tick and entry == "standup",
                        sit_toggle=tick == rise_tick and entry in ("sit", "restored"),
                    )
                proc.stdin.write(json.dumps(inputs) + "\n")
                proc.stdin.flush()
                feedback = json.loads(proc.stdout.readline())
                goal = np.array(feedback["goal"])[ids]
                if rise_from and entry == "replay":
                    o = frames[tick]["output"]
                    goal = np.array(o["sent"])[active]
                    feedback.update(
                        policy="replay",
                        kp=o["kp"],
                        desired=o["safe"],
                        limited=[
                            abs(a - b) > 1e-8 and i != 9
                            for i, (a, b) in enumerate(zip(o["bounded"], o["safe"]))
                        ],
                    )
                last = states[-1]["goal"] if states else q
                error = np.max(np.abs(raw[ids] - np.rint(zero + last * sign / unit)))
                if mode == "full" and np.any((goal < bounds[0]) | (goal > bounds[1])):
                    raise ValueError("outside measured envelope")
                target = (goal - zero) * unit * sign
                contact = set()
                for c in d.contact:
                    if m.geom("floor").id in c.geom:
                        contact.update(m.geom_bodyid[c.geom])
                states.append(
                    dict(
                        t=t - rise_tick / 50 if rise_from else t,
                        support=np.array(
                            [
                                m.body(name).id in contact
                                for name in ("trunk_base", "leg", "leg_2")
                            ]
                        ),
                        pitch=np.degrees(np.arcsin(gravity[0])),
                        roll=np.degrees(np.arctan2(-gravity[1], -gravity[2])),
                        head_low=feedback["head_low"],
                        flight_ms=0.0,
                        load_n=np.zeros(4),
                        airborne_ms=0.0,
                        error=error,
                        qpos=d.qpos.copy(),
                        tilt=np.degrees(np.arccos(np.clip(-gravity[2], -1, 1))),
                        foot=np.array([b in contact for b in feet]),
                        cmd=cmd[0] or cmd[1] or cmd[2],
                        goal=target,
                        **{k: feedback[k] for k in ("policy", "limited", "desired")},
                    )
                )
                if gravity[2] > -0.5 or d.qpos[2] < 0.05:
                    break
                if motor == "m6":
                    act.kp = actuator_scale * (
                        np.array(feedback["kp"])[active] if not kp else kp
                    )
                for _ in range(substeps):
                    queue.append(target)
                    if motor == "m6":
                        ctrl.q_target[:] = queue[0]
                        ctrl.update()
                    else:
                        d.ctrl[aids] = queue[0]
                    mj.mj_step(m, d)
                    if (sit or staged or rise_from) and tick:
                        support = set()
                        for j, c in enumerate(d.contact):
                            if m.geom("floor").id in c.geom:
                                body = max(m.geom_bodyid[c.geom])
                                support.add(body)
                                if body in load_bodies:
                                    mj.mj_contactForce(m, d, j, wrench)
                                    states[-1]["load_n"][load_bodies.index(body)] += (
                                        wrench[0] / substeps
                                    )
                        if not support.intersection(feet):
                            states[-1]["flight_ms"] += dt * 1000
                        if not support:
                            states[-1]["airborne_ms"] += dt * 1000
        finally:
            proc.stdin.close()
    return {k: np.array([s[k] for s in states]) for k in states[0]}


def summary(log):
    x, y, z = log["qpos"][:, :3].T
    t = log["t"]
    switches = np.r_[0, np.flatnonzero(log["policy"][1:] != log["policy"][:-1]) + 1]
    result = {
        "elapsed_s": round(float(t[-1] - t[0] + 0.02), 3),
        "fell": bool(log["tilt"][-1] > 60 or z[-1] < 0.05),
        "policies": log["policy"][switches].tolist(),
        "max_error_counts": int(log["error"].max()),
        "min_z": round(float(z.min()), 4),
        "peak_tilt": round(float(log["tilt"].max()), 2),
        "limited": int(log["limited"][:, active].any(1).sum()),
    }
    if "plant_left" in log["policy"]:
        result["stood"] = bool(
            np.all(log["policy"][-50:] == "stand")
            and z[-50:].min() > 0.10
            and log["tilt"][-50:].max() < 10
        )
        result["both_feet_off_ms"] = float(log["flight_ms"].sum())
        result["airborne_ms"] = float(log["airborne_ms"].sum())
        result["final_height_mm"] = round(1000 * z[-1], 1)
    if not result["fell"] and log["cmd"].any():
        i, j = np.flatnonzero(log["cmd"])[[0, -1]]
        j += 1
        result.update(
            dx_m=round(float(x[j] - x[i]), 4),
            dy_m=round(float(y[j] - y[i]), 4),
            touchdowns=np.sum(
                np.diff(log["foot"][i:j].astype(int), axis=0) > 0, axis=0
            ).tolist(),
            final_1s_span_m=round(float(np.hypot(np.ptp(x[-50:]), np.ptp(y[-50:]))), 4),
            after_stop_dx_m=round(float(x[-1] - x[j]), 4),
        )
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--mode", choices=["full", "travel", "reference"], default="full")
    p.add_argument("--motor", choices=["m6", "position"], default="m6")
    p.add_argument("--scene", choices=["scene", "scene_walk"], default="scene")
    p.add_argument("--start", choices=["STAND", "INIT"], default="STAND")
    p.add_argument("--ramp", default=100, type=int)
    p.add_argument("--delay", default=12, type=int)
    p.add_argument("--vx", default=0.12, type=float)
    p.add_argument("--vy", default=0.0, type=float)
    p.add_argument("--yaw", default=0.0, type=float)
    p.add_argument("--rear-g", type=float, default=0.0)
    p.add_argument(
        "--shin-mm", type=float, default=0.0, help="下腿等效接触余量，单位 mm"
    )
    p.add_argument("--speed-lag", type=int, default=0, help="额外速度寄存器延迟拍数")
    p.add_argument(
        "--landing", action="store_true", help="与 --sit 一起复用实机下坐头颈时序"
    )
    p.add_argument(
        "--park",
        action="store_true",
        help="与 --sit 一起在坐稳后带力低头，仿真保持供力",
    )
    p.add_argument("--sit-neck", type=float, default=0.0)
    p.add_argument("--rise-neck", type=float)
    p.add_argument("--current", default=default_current, type=float)
    p.add_argument("--play", default=1.0, type=float)
    p.add_argument("--kp", default=0, type=int)
    p.add_argument(
        "--actuator-scale",
        type=float,
        default=1.0,
        help="仅缩放 BAM 仿真执行器的等效响应，实机增益不变",
    )
    p.add_argument("--duration", type=float, default=3.0)
    p.add_argument(
        "--sit", action="store_true", help="站立两秒后坐下，按 duration 保持后再起立"
    )
    p.add_argument("--hold", action="store_true", help="回中后保持 Home，不启动策略")
    p.add_argument(
        "--staged", help="坐姿 JSON 或分步起立控制帧 .jsonl.xz，先落脚再起身"
    )
    p.add_argument(
        "--rise-from", help="坐姿 JSON 或控制帧 .jsonl.xz，duration 为起立前坐稳时间"
    )
    p.add_argument(
        "--entry",
        choices=("sit", "restored", "boot", "standup", "recover", "replay"),
        default="sit",
    )
    p.add_argument("--vin", type=float, default=7.4)
    p.add_argument("--save")
    a = vars(p.parse_args())
    save = a.pop("save")
    log = run(**a)
    print(json.dumps({"setup": a, "result": summary(log)}, indent=2))
    if save:
        out.mkdir(parents=True, exist_ok=True)
        np.savez(out / (save + ".npz"), **log)
