"""r16 workbench view. No serial, ctypes, device path or write method."""

import math
import statistics
import struct
import time
from types import SimpleNamespace

from status import rpc


def snapshot():
    response = rpc("gateway.status")
    if not response["frame"] or response["age_us"] > 100000:
        raise RuntimeError("robotd 没有新鲜反馈，拒绝用旧位置标定")
    return response


def smag(x, bit=32768):
    return x if x >= 0 else bit - x


class Gateway:
    """Only the daemon may discover IDs. Combine its boot dump with current 56..70."""

    def __init__(self, *_):
        self.data = snapshot()
        self.last = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def ping(self, sid):
        return 0 if sid in self.data["startup"]["ids"] else None

    def read(self, sid, addr, n):
        if self.ping(sid) is None:
            return None
        if not 0 <= addr < addr + n <= 71:
            raise ValueError("只允许地址 0..70")
        info = self.data["startup"]
        i = info["ids"].index(sid)
        raw = bytearray(info["registers"][i])
        f = self.data["frame"]["sample"]
        struct.pack_into(
            "<HHHBBBBBHH",
            raw,
            56,
            smag(f["pos"][i]),
            smag(f["speed"][i]),
            smag(f["load"][i], 1024),
            *(f[key][i] for key in ("voltage", "temp", "queued", "status", "moving")),
            smag(f["target"][i]),
            smag(f["current"][i]),
        )
        return bytes(raw[addr : addr + n])

    def motion(self):
        deadline = time.monotonic() + 0.2
        while True:
            sample = self.data["frame"]["sample"]
            if sample["seq"] != self.last:
                self.last = sample["seq"]
                return SimpleNamespace(**{**sample, "seq": sample["imu_seq"]})
            if time.monotonic() > deadline:
                raise RuntimeError("反馈序号冻结")
            time.sleep(0.005)
            self.data = snapshot()

    def exchange(self):
        m = self.motion()
        f = self.data["frame"]["sample"]
        return (0 if f["updated"] == 32767 and not f["written"] else 6), None, m


def test_imu(bus, args, config, to_trunk):
    axes = args.get("axes") or config.get("imu_axes", "y,x,-z")
    samples = []
    start = time.monotonic()
    while time.monotonic() - start < float(args.get("seconds", 2)):
        m = bus.motion()
        if not all(
            math.isfinite(x) for v in (m.accel, m.gyro, m.gravity, m.q) for x in v
        ):
            raise RuntimeError("IMU 数据无效")
        if not 0.98 <= math.hypot(*m.q) <= 1.02:
            raise RuntimeError("四元数范数异常")
        if samples and any(a == b for a, b in zip(m.seq, samples[-1].seq)):
            raise RuntimeError("六轴或融合未更新")
        samples.append(m)
        time.sleep(0.008)
    if len(samples) < 5:
        raise RuntimeError("IMU 样本不足")
    dt = (m.ticks[1] - samples[0].ticks[1]) * m.tick_us / 1e6
    rate = ((m.seq[1] - samples[0].seq[1]) % 2**32) / dt
    gyro = [
        list(map(math.degrees, a))
        for a in zip(*(to_trunk(s.gyro, axes) for s in samples))
    ]
    mean, std = list(map(statistics.mean, gyro)), list(map(statistics.pstdev, gyro))
    norm = math.hypot(*m.q)
    w, x, y, z = (v / norm for v in m.q)
    gs = [2 * (w * y - x * z), -2 * (y * z + w * x), 2 * (x * x + y * y) - 1]
    gx, gy, gz = to_trunk(gs, axes)
    for angle, axis in (
        (-config.get("imu_pitch_trim_deg", 0), 1),
        (-config.get("imu_roll_trim_deg", 0), 0),
    ):
        a = math.radians(angle)
        co, si = math.cos(a), math.sin(a)
        if axis:
            gx, gz = co * gx + si * gz, co * gz - si * gx
        else:
            gy, gz = co * gy - si * gz, co * gz + si * gy
    problems = []
    if not 450 <= rate <= 550:
        problems.append(f"融合输出 {rate:.1f} Hz 异常")
    if max(std) > float(args.get("max_gyro_std", 1)) or max(map(abs, mean)) > 5:
        problems.append("请复查静止噪声和陀螺零偏")
    return dict(
        ok=not problems,
        problems=problems,
        fw="PDB Gateway",
        quat=list(m.q),
        quat_norm=round(norm, 5),
        axes=axes,
        rate_hz=round(rate, 1),
        reads=len(samples),
        gyro_mean_dps=mean,
        gyro_std_dps=std,
        gravity_sensor=gs,
        projected=[gx, gy, gz],
        pitch_deg=round(math.degrees(math.atan2(gx, math.hypot(gy, gz))), 1),
        roll_deg=round(math.degrees(math.atan2(-gy, -gz)), 1),
        ticks=list(m.ticks),
        seq=list(m.seq),
        published_us=list(m.published),
        tick_us=m.tick_us,
        accel=list(m.accel),
        gravity=list(m.gravity),
        gyro=list(m.gyro),
    )
