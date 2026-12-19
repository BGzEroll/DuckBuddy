"""Board backend for the r16 bring-up agent. No serial fallback."""
import ctypes as c
import math
import os
import statistics
import time

lib = c.CDLL("libduckgateway.so")
U, P = c.c_uint32, c.c_void_p


class Motion(c.Structure):
    _fields_ = [("ticks", c.c_uint64 * 2), ("seq", U * 2), ("published", U * 2),
                ("granted", U), ("tick_us", c.c_float), ("gyro", c.c_float * 3),
                ("accel", c.c_float * 3), ("q", c.c_float * 4), ("gravity", c.c_float * 3)]


class Motor(c.Structure):
    _fields_ = [("velocity", c.c_float), ("volts", c.c_float), ("position", c.c_int16),
                ("current", c.c_int16), ("temperature", c.c_uint8), ("status", c.c_uint8)]


lib.gw_open.argtypes = [c.POINTER(P), P, U]
lib.gw_close.argtypes = [P]
lib.gw_close.restype = None
lib.gw_imu.argtypes = [P, c.POINTER(Motion)]
lib.gw_exchange.argtypes = [P, c.POINTER(Motor), c.POINTER(Motion)]
lib.gw_ping.argtypes = [P, c.c_uint8]
lib.gw_configure.argtypes = [P, c.c_uint8, c.c_uint8, c.c_uint8]
lib.gw_read.argtypes = lib.gw_write.argtypes = [P, P, U, c.c_uint8, U, P]
lib.gw_relax.argtypes = [P]


def check(rc):
    if rc == 255:
        raise RuntimeError("Gateway 未确认交接，已禁止发送。立即断舵机电，检查接线后整机断电重启")
    if rc:
        raise RuntimeError(os.strerror(-rc) if rc < 0 else f"PDB 事务失败，结果码 {rc}")


def servo(sid):
    if not 0 <= sid < 254 or sid == 200:
        raise ValueError(f"非法舵机 ID {sid}")
    return sid


class Gateway:
    baud = 1000000

    def __init__(self, port, baud, ids=()):
        if baud != self.baud or port != "/dev/pdb-uart7":
            raise RuntimeError("仅支持 /dev/pdb-uart7，1 Mbps")
        self.h = P()
        self.count = len(ids)
        self.driven = set()
        check(lib.gw_open(c.byref(self.h), bytes(ids), self.count))

    def close(self):
        lib.gw_close(self.h)
        self.h = None

    def ping(self, sid):
        rc = lib.gw_ping(self.h, servo(sid))
        if rc == 3:  # 合法完成帧，舵机没有应答
            return None
        check(rc)
        return 0

    def read(self, sid, addr, n, tries=1):
        if not 0 <= addr < addr + n <= 71:
            raise ValueError("仅可读 0..70")
        buf = c.create_string_buffer(n)
        rc = lib.gw_read(self.h, bytes([servo(sid)]), 1, addr, n, buf)
        if rc == 3:
            return None
        check(rc)
        return buf.raw

    def configure(self, sid, addr, value):
        if addr == 5 and sid != value:
            if any(self.ping(value) is not None for _ in range(2)):
                raise RuntimeError(f"ID {value} 已占用")
        if not 0 <= value <= 255:
            raise ValueError("超出寄存器范围")
        check(lib.gw_configure(self.h, servo(sid), addr, value))
        return 0

    def write(self, sid, addr, data, tries=1):
        if sid == 254 and addr == 40 and bytes(data) == b'\0':
            check(lib.gw_relax(self.h))
            return 0
        if addr in (5, 8, 33):
            return self.configure(sid, addr, data[0])
        if addr == 42:
            if len(data) != 6 or int.from_bytes(data[:2], "little") > 4095:
                raise ValueError("需要单圈目标、限流、限速")
            if not 1 <= int.from_bytes(data[2:4], "little") <= 2047 or not 1 <= int.from_bytes(data[4:], "little") <= 32767:
                raise ValueError("限流或限速无效")
        if addr < 40 and self.r8(sid, 40) != 0:
            raise RuntimeError("写 EEPROM 前必须确认卸力")
        raw = bytes(data)
        if addr == 42 or (addr == 40 and raw == b"\x01"):
            self.driven.add(sid)
        check(lib.gw_write(self.h, bytes([servo(sid)]), 1, addr, len(raw), raw))
        if addr < 40:
            time.sleep(0.03)
        if self.read(sid, addr, len(raw)) != raw:
            raise RuntimeError(f"ID {sid} 寄存器 {addr} 回读失败")
        if addr == 40 and raw == b"\x00":
            self.driven.discard(sid)
        return 0

    def calibrate_position(self, sid, target):
        pos = self.pos(sid)
        v = self.r16(sid, 31)
        if pos is None or v is None or not 0 <= pos <= 4095:
            raise RuntimeError("标定需要单圈位置和旧偏移")
        old = -(v & 32767) if v & 32768 else v
        offset = (old + pos - target + 2048) % 4096 - 2048
        self.w16(sid, 31, (32768 - offset) if offset < 0 else offset)

    def reset_turns(self, sid):
        raise RuntimeError(f"ID {sid} 多圈读数。Gateway 不支持清圈，卸力、断舵机电再上电后复查")

    def motion(self):
        m = Motion()
        check(lib.gw_imu(self.h, c.byref(m)))
        return m

    def exchange(self):
        motors = (Motor * self.count)()
        m = Motion()
        rc = lib.gw_exchange(self.h, motors, c.byref(m))
        if rc == 255:
            check(rc)
        return rc, motors, m


def test_imu(bus, args, config, to_trunk):
    axes = args.get("axes") or config.get("imu_axes", "y,x,-z")
    samples = []
    start = time.monotonic()
    while time.monotonic() - start < float(args.get("seconds", 2)):
        m = bus.motion()
        if not all(math.isfinite(x) for v in (m.accel, m.gyro, m.gravity, m.q) for x in v):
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
    gyro = [list(map(math.degrees, a)) for a in zip(*(to_trunk(s.gyro, axes) for s in samples))]
    mean, std = list(map(statistics.mean, gyro)), list(map(statistics.pstdev, gyro))
    norm = math.hypot(*m.q)
    w, x, y, z = (v / norm for v in m.q)
    gs = [2*(w*y-x*z), -2*(y*z+w*x), 2*(x*x+y*y)-1]
    gx, gy, gz = to_trunk(gs, axes)
    for angle, axis in ((-config.get("imu_pitch_trim_deg", 0), 1), (-config.get("imu_roll_trim_deg", 0), 0)):
        a = math.radians(angle)
        co, si = math.cos(a), math.sin(a)
        if axis:
            gx, gz = co*gx + si*gz, co*gz - si*gx
        else:
            gy, gz = co*gy - si*gz, co*gz + si*gy
    problems = []
    if not 450 <= rate <= 550:
        problems.append(f"融合输出 {rate:.1f} Hz 异常")
    if max(std) > float(args.get("max_gyro_std", 1)) or max(map(abs, mean)) > 5:
        problems.append("请复查静止噪声和陀螺零偏")
    return dict(ok=not problems, problems=problems, fw="PDB Gateway", quat=list(m.q),
                quat_norm=round(norm, 5), axes=axes, rate_hz=round(rate, 1), reads=len(samples),
                gyro_mean_dps=mean, gyro_std_dps=std, gravity_sensor=gs, projected=[gx, gy, gz],
                pitch_deg=round(math.degrees(math.atan2(gx, math.hypot(gy, gz))), 1),
                roll_deg=round(math.degrees(math.atan2(-gy, -gz)), 1), ticks=list(m.ticks),
                seq=list(m.seq), published_us=list(m.published), tick_us=m.tick_us,
                accel=list(m.accel), gravity=list(m.gravity), gyro=list(m.gyro))
