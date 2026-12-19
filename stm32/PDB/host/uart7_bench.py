"""15 只台架，ID 100 到 86。默认只读，--hold 和 --partial 会上力，仅限空载。"""
import argparse
import math
import statistics
import struct
import time

import gateway as g
from uart7 import exchange, open_uart, transact

IDS = bytes(range(100, 85, -1))


def read_registers(fd, seq, address, width):
    packet = g.frame(g.SYNC_READ, seq, bytes([address, width, len(IDS)]) + IDS)
    r, _ = transact(fd, packet, g.SYNC_READ, seq)
    if r["status"] or bytes(i for i, _, _ in r["feedback"]) != IDS:
        raise IOError("配置读取失败")
    return [v for _, _, v in r["feedback"]]


def test(fd, args):
    targets = []
    if args.hold or args.partial:
        for i, d in zip(IDS, read_registers(fd, 0, 0, 71)):
            pos = int.from_bytes(d[56:58], "little")
            if (d[3:5] != b"\x0a\x1f" or d[33] or d[40] or d[55] != 1 or
                    d[65] or pos > 4095 or not 60 <= d[62] <= 84):
                raise RuntimeError(f"ID {i} 未满足空载测试配置")
            targets.append((i, struct.pack("<HHH", pos, 240, 6)))
        if args.partial:
            targets = targets[:1]
    elapsed, slack = [], []
    released = True
    period = round(1e9 / args.hz) if args.hz else 0
    start = time.monotonic_ns()
    try:
        for i in range(args.count):
            due = start + period*i
            wait = due - time.monotonic_ns()
            if wait > 0:
                time.sleep(wait/1e9)
            before = time.monotonic_ns()
            released = False
            try:
                result = exchange(fd, (i+1) & 65535, IDS, targets, shared=not args.full)
            except ValueError:
                # 已收到有效完成帧，但设备报错或旁听数据不完整。
                released = True
                raise
            released = True
            if result["updated"] != 0x7fff or any(d[9] for _, _, d in result["feedback"]):
                raise IOError("反馈不完整或舵机报告错误")
            end = time.monotonic_ns()
            elapsed.append((end-before)/1000)
            if period:
                slack.append((due+period-end)/1000)
    finally:
        # 没有合法完成帧，不能擅自再发一笔。断电是此台架最后的停止手段。
        if targets and not released:
            print("总线交接未确认，可能仍有扭矩，请断开舵机供电！")
        elif targets:
            packet = g.frame(g.SYNC_WRITE, 0, bytes([40, 1, len(IDS)]) +
                             b"".join(bytes([i, 0]) for i in IDS))
            transact(fd, packet, g.SYNC_WRITE, 0)
            if any(v[0] for v in read_registers(fd, 1, 40, 1)):
                raise RuntimeError("未确认全部卸力")
            print("已读回 15 只卸力")
    print(f"{len(elapsed)} 组，{1e9*len(elapsed)/(end-start):.2f} Hz，"
          f"往返均值 {statistics.mean(elapsed):.1f} µs，"
          f"P99 {sorted(elapsed)[math.ceil(.99*len(elapsed))-1]:.1f} µs，最大 {max(elapsed):.1f} µs")
    if slack:
        print(f"超期 {sum(t < 0 for t in slack)} 次，最小余量 {min(slack):.1f} µs")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--hz", type=int, default=0, help="0 为收到完成帧后立即启动下一笔")
    parser.add_argument("--full", action="store_true", help="由 PDB 完整转发")
    motion = parser.add_mutually_exclusive_group()
    motion.add_argument("--hold", action="store_true", help="全部上力并写原位目标")
    motion.add_argument("--partial", action="store_true", help="只写第一台原位目标")
    args = parser.parse_args()
    if args.count < 1 or args.hz < 0:
        parser.error("组数必须为正，频率不能为负")
    with open_uart() as port:
        test(port, args)
