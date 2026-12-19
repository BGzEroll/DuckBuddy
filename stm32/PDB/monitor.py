#!/usr/bin/env python3
"""解码 IMU RTT 数据，按秒显示。--record 保存二进制原流。"""
import argparse
import math
import socket
import struct
import time
from collections import namedtuple

Stats = namedtuple("Stats", """
    bursts empty timestamps axes fusion gaps incomplete errors dropped bytes
    checks level backlog overflow extra period idle stack
    transfer transfer_max timer timer_max dma dma_max parse parse_max response response_max
    irq_count scheduled busy_end
    step divider words split_axes split_fusion misses busy_skips full_skips overlap queued load_irqs wakeups
""", defaults=(48, 1, 4) + (0,)*9)  # 9158f5d 的 31 字统计包
AXES, FUSION, STATUS, CLOCK, SERVO = 1, 2, 3, 4, 5
Servo = namedtuple("Servo", """
    received_us position velocity current voltage load temperature movement status id
    position_raw speed_raw current_raw ok failed skipped group_us index count slow_us current_us
""", defaults=(0, 0, 1, None, None))


def signed(x, sign):
    return -(x & (sign-1)) if x & sign else x & (sign-1)


def tick_us(fine):
    return 1e6 / (46080 * (1 + 0.0013 * fine))


def live_records(log=None):
    while True:
        try:
            with socket.create_connection(("127.0.0.1", 9090), timeout=1.5) as sock:
                yield from records(sock.recv, log)
        except OSError:
            pass
        yield None
        time.sleep(0.5)


def cycle_records(data, cache):
    from host.gateway import decode, EXCHANGE
    size = data[2] + 128*data[3]
    seq, = struct.unpack_from("<H", data, size)
    d = decode(data[:size], EXCHANGE, seq)
    aux = {i: (t, v) for i, t, v in d["slow"]}
    group = d["feedback"][-1][1]
    for i, stamp, v in d["feedback"]:
        device = data[size+2+i]
        pos = signed(int.from_bytes(v[:2], "little"), 32768)
        speed = signed(int.from_bytes(v[2:4], "little"), 32768) if len(v)>=4 else None
        load = signed(int.from_bytes(v[4:6], "little"), 1024) if len(v)>=6 else None
        if len(v)==15:
            aux[i]=(stamp, v[6:])
        s = cache.setdefault(device, {})
        if i in aux:
            t, raw = aux[i]
            if len(raw)==9:
                s.update(voltage=raw[0]/10, temp=raw[1], status=raw[3], moving=raw[4], slow_us=t)
            s.update(current=signed(int.from_bytes(raw[-2:],"little"),32768), current_us=t)
        yield Servo(stamp, pos*math.tau/4096, speed*0.732*math.tau/60 if speed is not None else None,
                    None, s.get("voltage"), load, s.get("temp"), s.get("moving"), s.get("status"),
                    device, pos, speed, s.get("current"), d["sequence"], 0, 0, group, i,
                    len(d["feedback"]), s.get("slow_us"), s.get("current_us"))


def records(read, log=None):
    cache = {}
    buf = bytearray()
    while data := read(8192):
        if log:
            log.write(data)
        buf.extend(data)
        while len(buf) >= 4:
            magic, kind, fine, words = struct.unpack_from("<BBbB", buf)
            if magic != 0xda or not (kind == 0xb1 and 7 <= words <= 59 or
                                    kind == 0xb4 and words in (31, 42, len(Stats._fields)) or kind == 0xb5 and words == 2 or
                                    kind == 0xb7 and words in (11, 13) or
                                    kind == 0xb8 and words in range(6, 77, 5) or
                                    kind == 0xb9 and words >= 36):
                del buf[0]
                continue
            end = 4 + words*4
            if len(buf) < end:
                break
            if kind == 0xb4:
                yield STATUS, fine, Stats(*struct.unpack_from(f"<{words}I", buf, 4))
            elif kind == 0xb9:
                for record in cycle_records(buf[4:end], cache):
                    yield SERVO, fine, record
            elif kind == 0xb8:
                sequence, = struct.unpack_from("<I", buf, 4)
                group_us, = struct.unpack_from("<I", buf, end - 20)
                count = (words - 1) // 5
                for i in range(count):
                    t, device, pos, vel, load, v, temp, _, status, moving, _, current = struct.unpack_from(
                        "<IB3H5B2H", buf, 8 + 20*i)
                    pos, vel, current = (signed(x, 0x8000) for x in (pos, vel, current))
                    yield SERVO, fine, Servo(t, pos*math.tau/4096, vel*0.732*math.tau/60,
                                             None, v/10, signed(load, 0x400),
                                             temp, moving, status, device, pos, vel, current,
                                             sequence, 0, 0, group_us, i, count)
            elif kind == 0xb7:
                yield SERVO, fine, Servo(*struct.unpack_from("<I4fh4B3h4I2H" if words == 13 else "<I4fh4B3h3I", buf, 4))
            elif kind == 0xb5:
                yield CLOCK, fine, struct.unpack_from("<II", buf, 4)
            else:
                ticks, cycles = struct.unpack_from("<QI", buf, 4)
                pos = 16
                while pos < end:
                    tag, = struct.unpack_from("<I", buf, pos)
                    sensor = tag >> 30
                    size = 16 if sensor == 1 else 24
                    if not sensor or pos+size > end:
                        break
                    stamp = ticks + ((tag >> 20) & 1023)
                    pub = (cycles + (tag & 0xfffff)) & 0xffffffff
                    if sensor == 1:
                        yield AXES, fine, (stamp, pub, *struct.unpack_from("<6h", buf, pos+4))
                    else:
                        x, y, z, *raw = struct.unpack_from("<3e6h", buf, pos+4)
                        q = rotation(x, y, z, sensor == 3)
                        yield FUSION, fine, (stamp, pub, *q, *raw)
                    pos += size
            del buf[:end]


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def rotation(x, y, z, negative):
    # 与 MCU 一样按 float32 累加，避免接近 180° 时放大舍入差异。
    norm2 = f32(f32(x*x + y*y) + z*z)
    if norm2 > 1:
        k = f32(1 / f32(math.sqrt(norm2)))
        q = (0., f32(x*k), f32(y*k), f32(z*k))
    else:
        q = (f32(math.sqrt(f32(1-norm2))), x, y, z)
    return tuple(-v for v in q) if negative else q


def physical(kind, v):
    if kind == AXES:
        return [x*0.000244*9.80665 for x in v[:3]] + [math.radians(x*0.035) for x in v[3:]]
    return list(v[:4]) + [x*0.000061*9.80665 for x in v[4:7]] + [math.radians(x*0.004375) for x in v[7:]]


def sample(kind, values, us):
    if kind == SERVO:
        s = values
        return (f"ID {s.id} RX={s.received_us} µs θ={s.position:.5f} rad ω={s.velocity} rad/s "
                f"电流计数={s.current_raw} 采于 {s.current_us} µs {s.voltage} V {s.temperature} °C "
                f"低频采于 {s.slow_us} µs 负载={s.load} 状态={s.status} 组序号={s.ok}")
    ticks, pub, *raw = values
    v = physical(kind, raw)
    prefix = f"t32={ticks & 0xffffffff} t64={ticks} ({ticks*us/1e6:.6f}s) TIM2={pub}"
    def vector(data):
        return "(" + ", ".join(f"{x:+.6f}" for x in data) + ")"
    if kind == AXES:
        return f"{prefix} a={vector(v[:3])} m/s² ω={vector(v[3:])} rad/s"
    return (f"{prefix} q(wxyz)={vector(v[:4])} gravity={vector(v[4:7])} m/s² "
            f"bias={vector(v[7:])} rad/s")


def monitor(source, show_all):
    latest = {}
    for frame in source:
        if frame is None:
            if latest:
                print("RTT 中断，正在重连…", flush=True)
            latest.clear()
            continue
        kind, fine, s = frame
        us = tick_us(fine)
        if kind == CLOCK:
            continue
        if kind != STATUS:
            if show_all:
                print(sample(kind, s, us))
            latest[(kind, s.index if kind == SERVO else 0)] = s
            continue
        print(f"六轴 {s.axes} Hz  SFLP {s.fusion} Hz  TS {s.timestamps} Hz  FINE {fine}  tick {us:.4f} µs")
        print(f"DMA {s.bursts}/s × {s.words} 字  CPU {100*(1-s.idle/s.period):.2f}%  时隙 {s.step} tick  "
              f"FIFO {s.level}/{s.backlog} 字  溢出 {s.overflow}  补读 {s.extra}")
        if s.irq_count:
            print(f"栈峰值 {s.stack} B  传输 {s.transfer/s.bursts/64:.2f} µs  IMU 中断体 {100*(s.timer+s.dma)/s.period:.2f}%  "
                  f"TIM/DMA/解析峰值 {s.timer_max/64:.2f}/{s.dma_max/64:.2f}/{s.parse_max/64:.2f} µs")
        print(f"间隔异常 {s.gaps}  残缺 {s.incomplete}  错误 {s.errors}  重排 {s.misses}  跳过 {s.busy_skips+s.full_skips}  RTT {s.bytes} B/s 丢弃 {s.dropped} 条")
        if not show_all:
            for key in sorted(latest):
                print(sample(key[0], latest[key], us))
        latest.clear()
        print(flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true", help="打印每条样本")
    files = parser.add_mutually_exclusive_group()
    files.add_argument("--record", help="录制到指定文件")
    files.add_argument("--read", help="回放二进制记录")
    args = parser.parse_args()
    try:
        if args.read:
            with open(args.read, "rb") as f:
                monitor(records(f.read), args.all)
        elif args.record:
            with open(args.record, "wb") as f:
                monitor(live_records(f), args.all)
        else:
            monitor(live_records(), args.all)
    except KeyboardInterrupt:
        pass
