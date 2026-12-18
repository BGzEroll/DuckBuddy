#!/usr/bin/env python3
"""OpenOCD RTT 二进制流，默认每秒显示两类数据各自的最新样本。"""
import argparse
import math
import socket
import struct
import time

formats = {1: struct.Struct("<Q6h"), 2: struct.Struct("<Q4f6h"), 3: struct.Struct("<19I")}


def live_records():
    """断线时用 None 分隔会话，重连后重新找帧头。"""
    while True:
        try:
            sock = socket.create_connection(("127.0.0.1", 9090), timeout=1.5)
        except OSError:
            time.sleep(0.5)
            continue
        with sock:
            try:
                yield from records(sock)
            except OSError:
                pass
        yield None
        time.sleep(0.5)


def records(sock):
    buf = bytearray()
    while data := sock.recv(4096):
        buf.extend(data)
        while len(buf) >= 4:
            if buf[:2] != b"\xda\x6b" or buf[2] not in formats:
                del buf[0]
                continue
            kind, fine = struct.unpack_from("<Bb", buf, 2)
            fmt = formats[kind]
            length = fmt.size + 4
            if len(buf) < length:
                break
            yield kind, fine, fmt.unpack_from(buf, 4)
            del buf[:length]


def vector(values):
    return "(" + ", ".join(f"{v:+.6f}" for v in values) + ")"


def physical(kind, v):
    if kind == 1:
        return [x * 0.000244 * 9.80665 for x in v[:3]] + [math.radians(x*0.035) for x in v[3:]]
    return list(v[:4]) + [x * 0.000061 * 9.80665 for x in v[4:7]] + [math.radians(x*0.004375) for x in v[7:]]


def sample(kind, values, us):
    ticks = values[0]
    v = physical(kind, values[1:])
    prefix = f"t32={ticks & 0xffffffff} t64={ticks} ({ticks*us/1e6:.6f}s)"
    if kind == 1:
        return f"{prefix} a={vector(v[:3])} m/s² ω={vector(v[3:])} rad/s"
    return (f"{prefix} q(wxyz)={vector(v[:4])} gravity={vector(v[4:7])} m/s² "
            f"bias={vector(v[7:])} rad/s")


def monitor(show_all):
    latest = {}
    for frame in live_records():
        if frame is None:
            latest.clear()
            print("RTT 中断，正在重连…", flush=True)
            continue
        kind, fine, values = frame
        us = 1e6 / (46080 * (1 + 0.0013 * fine))
        if kind != 3:
            if show_all:
                print(sample(kind, values, us))
            else:
                latest[kind] = values
            continue
        (n, empty, ts, axes, fusion, gaps, incomplete, errors, dropped, active,
         dma, peak, work, probes, age, peak_age, nf, fa, fp) = values
        print(f"六轴 {axes} Hz  SFLP {fusion} Hz  TS {ts} Hz  FINE {fine}  tick {us:.4f} µs")
        print(f"DMA {n}/s 均值/最大 {dma/n/64:.2f}/{peak/64:.2f} µs  空字 {empty}  "
              f"ISR {active/640000:.2f}%  完成处理峰值 {work/64:.2f} µs  "
              f"六轴时差 {age*us/max(probes,1):.1f}/{peak_age*us:.1f} µs (n={probes})  "
              f"SFLP 时差 {fa*us/max(nf,1):.1f}/{fp*us:.1f} µs (n={nf})")
        print(f"时间戳跳变 {gaps}  残缺 {incomplete}  错误 {errors}  RTT 丢包 {dropped}")
        for key in sorted(latest):
            print(sample(key, latest[key], us))
        latest.clear()
        print(flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true", help="打印 RTT 的每条样本")
    args = parser.parse_args()
    try:
        monitor(args.all)
    except KeyboardInterrupt:
        pass
