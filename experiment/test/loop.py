"""真实常驻进程、独立候选与原版 MuJoCo M6。只给链接虚拟总线的 sim 喂传感器。"""

import json, sys, os, tempfile, subprocess
from pathlib import Path
from collections import deque

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root), str(root / "train")]
os.chdir(root / "train")
from scene import starts, seed, scene, mj, np, s
from task import request
from bam.model import load_model
from bam.mujoco import MujocoController


def run(key="natural", mode="physics", gain=0.4):
    m, d = scene()
    pose = starts[key].copy()
    if mode == "regression":
        pose[14:28] = [0, 7, -22, 66, 7, -135, -30, 0, 0, 0, -7, 22, -66, -7]
        pose[28:] = 0
    seed(m, d, pose)
    mj.mj_forward(m, d)
    bam = load_model(str(s.src / "training/bam/params/hd1910/1910_m6.json"))
    bam.max_velocity.value = 250 * s.speed_unit
    act = bam.actuator
    act.vin = 7.38
    ctrl = MujocoController(bam, s.sw.POLICY_JOINTS, m, d)
    compute = act.compute_control

    def cap(target, q, dq, step):
        v = compute(target, q + d.qpos[8::2], dq, step)
        emf = bam.kt.value * dq
        span = bam.R.value * s.default_current
        return np.clip(np.clip(v, emf - span, emf + span), -act.vin * act.max_pwm, act.vin * act.max_pwm)

    act.compute_control = cap
    queue = deque([d.qpos[7::2].copy()] * 8, maxlen=8)
    # 仅注入事故观测。全部目标由本拍网络和实际发送历史产生。
    raised = key == "raised"
    history = "raised.csv" if raised else "capture.csv"
    end, fade = (53, 12) if raised else (25, 9)
    capture = np.loadtxt(root / "train" / history, delimiter=",") if mode in ("pressure", "record") else None
    if mode == "record":
        end = len(capture) if raised else len(capture) - 1
    mock = mode in ["regression", "fall", "pause", "late", "low", "fixed"]
    files = [root / "build/host" / x for x in ["example", "new"]]
    if mode == "assisted":
        files = files[:1]
    if mode == "crash":
        files[1] = root / "build/host/crash"
    cmd = [root / "build/host/sim", root / "transfer.onnx"]
    previous = "idle"
    worker = ""
    record = []
    count = 0
    first = None
    peak = 0
    hit = 0
    last_hit = -1
    max_jump = 0.0
    lowered = False
    released = False
    held = 0
    transitions = []
    handoff = []
    with tempfile.TemporaryDirectory() as tmp, subprocess.Popen(
        cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, cwd=tmp
    ) as proc:
        os.chdir(tmp)
        Path("manual-sim").symlink_to(root / "build/host/manual-sim")
        for k in range(1800):
            message = None
            if k == 25:
                try:
                    request("job", [files[0], "/bin/false"])
                    raise AssertionError
                except RuntimeError:
                    pass
            if k == 26:
                request("job", files).close()
            if mode == "regression" and k in (27, 28):
                message = request("pause" if k == 27 else "resume")
            if mode in ["pause", "interrupt"] and k in [36, 43]:
                message = request("pause" if k == 36 else "resume")
            if k == 38 or (mode == "fall" and k == 61):
                message = request("status")
            if mode == "fall" and k == 62:
                message = request("person-supports-whole-robot")
            if mode == "late" and k == 50:
                message = request("recover")
            if mode == "late" and k == 51:
                message = request("status")
            if previous == "seated" and mode == "full":
                message = request("release-supported")
            if mode == "low" and previous == "down" and k == first + 58:
                message = request("release-supported")
            if mode == "fall" and k >= 46:
                d.qpos[3:7] = [0.5, 0, 0.866, 0]
            if mode == "late" and k == 49:
                message = request("status")
            mj.mj_forward(m, d)
            q = d.qpos[7::2] + d.qpos[8::2]
            v = d.qvel[6::2] + d.qvel[7::2]
            quat = d.qpos[3:7].copy()
            gyro = d.qvel[3:6].copy()
            index = k - 26
            if capture is not None and 0 <= index < end:
                ratio = 1 if mode == "record" else np.clip((end - index) / fade, 0, 1)
                row = np.radians(capture[index])
                q = q + ratio * (row[:14] - q)
                v = v + ratio * (row[14:28] - v)
                gyro += ratio * (row[30:] - gyro)
                p, r = row[28:30] / 2
                rot = np.array(
                    [
                        np.cos(p) * np.cos(r),
                        np.cos(p) * np.sin(r),
                        np.sin(p) * np.cos(r),
                        -np.sin(p) * np.sin(r),
                    ]
                )
                quat += ratio * (rot - quat)
                quat /= np.linalg.norm(quat)
            raw = np.full((15, 2), 0, dtype=int)
            raw[:, 0] = 2048
            raw[9, 0] = {"folded": 2045, "raised": 2036}.get(key, 2025)
            raw[s.active, 0] = np.rint(2048 - q / s.unit)
            raw[s.active, 1] = np.rint(-v / s.speed_unit)
            if mock:
                raw[:, 1] = 0
            proc.stdin.write(
                " ".join(
                    map(
                        str,
                        [
                            12000000 if mode == "late" and k == 48 else 0,
                            *quat,
                            *gyro,
                            *raw.flatten(),
                        ],
                    )
                )
                + "\n"
            )
            proc.stdin.flush()
            a = proc.stdout.readline().split()
            assert a, (k, proc.poll())
            name, version = a[:2]
            rc, mask, low, sent, tick, writes, switches = map(int, a[2:9])
            reg = np.array(a[9:], dtype=int).reshape(15, 2)[s.active]
            u = (2048 - reg[:, 0]) * s.unit
            delta = np.degrees(np.max(abs(u - last))) if record and mask else 0.0
            pitch = np.degrees(np.arcsin(np.clip(2 * (quat[0] * quat[2] - quat[3] * quat[1]), -1, 1)))
            knee = np.degrees(q[3] - q[12])
            if message:
                reply = message.recv(1024).decode()
                print(reply, flush=True)
                if mode == "low" and previous == "down":
                    assert reply.startswith("denied ")
                else:
                    assert reply.startswith("ok ")
                if mode == "fall" and k == 61:
                    assert "fallen" in reply and "mask=7dff" in reply
                message.close()
            if mode == "fall" and k == 62:
                assert not writes and not switches
                line = proc.stdout.readline().strip()
                assert sorted(map(int, [x.split("=")[0] for x in line.split() if x.endswith("=0")])) == list(
                    range(10, 25)
                )
                print("manual", line)
                released = True
                break
            if previous == "seated" and mode == "full":
                assert name == "idle" and mask == 0 and not writes and switches == 1
                released = True
                break
            if k < 26:
                assert mask == 0 and not writes
            if k == 26:
                assert mask == 0x7DFF and rc == 2 and switches == 1 and writes == 1
                assert (reg[:, 0] == raw[s.active, 0]).all()
                delta = 0
            if mask:
                assert mask == 0x7DFF
                peak = max(peak, delta)
            if name != previous or version != worker or k % 100 == 99:
                print(
                    key,
                    k,
                    name,
                    version,
                    rc,
                    round(delta, 2),
                    "pitch/knee/head/nod",
                    np.round([pitch, knee, *np.degrees(q[5:7])], 1),
                    "height",
                    round(d.qpos[2], 4),
                    "low",
                    low,
                    flush=True,
                )
            if name != previous:
                if previous == "test" or previous == "down":
                    roll = np.degrees(
                        np.arctan2(
                            2 * (d.qpos[3] * d.qpos[4] + d.qpos[5] * d.qpos[6]),
                            1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2),
                        )
                    )
                    handoff.append([*np.degrees(u), *np.degrees(q), pitch, roll])
                transitions.append([k, previous, name, version, delta, reg[:, 0].tolist()])
                if name == "test":
                    assert delta == 0
                    count += 1
                if name == "down":
                    first = k
            if mode == "regression" and k == 28:
                print("resume from -135", np.degrees(last[5]), np.degrees(u[5]), np.degrees(u[5] - last[5]))
                assert writes == 1 and 0 < np.degrees(u[5] - last[5]) < 10
                break
            if k == 43 and mode in ["interrupt", "pause"]:
                assert delta < 6, delta
                print("resume delta", delta, "neck", np.degrees(u[5] - last[5]))
            if mode in ["interrupt", "pause"] and 36 <= k < 43:
                assert writes == 0
            if mode == "late" and k >= 48:
                assert writes == 0
            if mode == "low" and previous == "down" and k == first + 56:
                print("neck correction", np.degrees(last[5]), np.degrees(u[5]))
                lowered |= bool(writes and not switches and not low and u[5] < last[5])
            if name == "fallen":
                assert not writes
            if previous == "down" and name == "up":
                assert low and not writes and not switches and version != worker
            if previous == "test" and name == "down":
                assert not writes and not switches
            if k >= 28:
                max_jump = max(max_jump, delta)
            record.append(
                [
                    k,
                    name,
                    version,
                    rc,
                    mask,
                    low,
                    writes,
                    switches,
                    pitch,
                    knee,
                    delta,
                    d.qpos[2],
                    *np.degrees(q),
                    *np.degrees(u),
                ]
            )
            last = u
            previous = name
            worker = version
            if mode in ("physics", "interrupt", "crash", "pressure") and name == "seated":
                held += 1
                if held >= 50:
                    assert low and mask == 0x7DFF
                    break
            elif name == "seated" and low and mode != "full":
                break
            if name == "fallen" and mode != "fall":
                break
            if mode == "late" and k >= 51:
                assert name == "paused"
                break
            if mode == "record" and index < end - 1:
                continue
            if mode == "record" and index == end - 1:
                replay = np.array([x[12:] for x in record[-end:]])
                print(
                    "early neck error",
                    np.max(abs(replay[:, 5] - replay[:, 19])),
                    "last ankles",
                    replay[-1, [18, 27]],
                )
                print("last hips", replay[-1, [16, 25]], "last knees", replay[-1, [17, 26]])
                break
            if mode == "fixed":
                if name == "paused":
                    assert not writes and mask == 0x7DFF and k == 77
                    break
                assert k < 78
                continue
            if not mask:
                continue
            if mock:
                if name != "paused":
                    d.qpos[7::2] = u
                if name == "up" and k > 55:
                    d.qpos[7::2] = np.radians(starts["stand"][14:28])
                if name == "down" and k - first > 12:
                    d.qpos[7::2] = np.radians(starts["seat"][14:28])
                    if mode == "low" and k - first < 70:
                        # 头部尚未达标，随后反馈进一步偏高。
                        d.qpos[17] = np.radians(-53 if k - first < 55 else -40)
                if mode != "fall":
                    d.qpos[3:7] = [1, 0, 0, 0]
                continue
            act.kp = reg[:, 1] * gain
            for _ in range(10):
                queue.append(u)
                ctrl.q_target[:] = queue[0]
                ctrl.update()
                if mode == "assisted":
                    # 外部轻扶的合成回合，仅用于测试单轮交接。
                    a, b, c, e = d.qpos[3:7]
                    angles = np.array(
                        [
                            np.arctan2(2 * (a * b + c * e), 1 - 2 * (b * b + c * c)),
                            np.arcsin(np.clip(2 * (a * c - e * b), -1, 1)),
                        ]
                    )
                    d.qfrc_applied[3:5] = np.clip(-0.6 * (angles + 0.12 * d.qvel[3:5]), -0.18, 0.18)
                mj.mj_step(m, d)
                for contact in d.contact:
                    if min(contact.geom) == 0 and max(contact.geom) in [49, 56, 58]:
                        hit += 1
                        last_hit = k
        proc.stdin.close()
    os.chdir(root / "train")
    if mode in ("fall", "full"):
        assert released and proc.returncode == 0
    else:
        assert proc.returncode == 5
    if mode == "low":
        assert lowered
    if mode == "crash":
        assert worker == transitions[0][3]
    if mode in ("physics", "full", "interrupt") and previous == "seated":
        assert count == 2 and len(set(t[3] for t in transitions if t[2] == "test")) == 2
    print("last contact", last_hit, "max after projection", max_jump)
    print(
        "result",
        key,
        mode,
        previous,
        count,
        "peak",
        round(peak, 3),
        "contacts",
        hit,
        "shutdown",
        proc.returncode,
        flush=True,
    )
    if os.getenv("LOG"):
        Path(os.getenv("LOG")).write_text(
            json.dumps(dict(record=record, transitions=transitions, handoff=handoff))
        )
    if mode in ("physics", "interrupt", "crash", "pressure") and previous == "seated":
        assert held >= 50
    return previous, count


if __name__ == "__main__":
    if sys.argv[1] == "suite":
        for key, mode in [
            ("natural", "physics"),
            ("low", "physics"),
            ("curl", "physics"),
            ("deep", "physics"),
            ("deep", "interrupt"),
            ("deep", "pause"),
            ("deep", "regression"),
            ("natural", "full"),
            ("natural", "low"),
            ("natural", "crash"),
            ("deep", "fall"),
            ("natural", "late"),
            ("natural", "fixed"),
            ("folded", "physics"),
            ("folded", "pressure"),
            ("raised", "physics"),
            ("raised", "pressure"),
        ]:
            state, count = run(key, mode)
            if mode not in ("fall", "late", "regression", "fixed"):
                assert (state, count) == ("seated", 2)
    else:
        run(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 0.4)
