#!/usr/bin/env python3
"""配合 make bench 使用。只有 set-id、mode0、off、move 四条命令会写舵机。"""
import argparse
import socket
import struct
import subprocess
import time
from pathlib import Path

ops = {"ping": 1, "read": 2, "feedback": 3, "sync": 4, "mode0": 5,
       "off": 6, "move": 7, "changes": 8, "probe": 9, "set-id": 10}
elf = "build/imu-profile-6400x3-ha1-load0-d32-b1-s1-1000-n2-w500.elf"


def request(sock, command):
    sock.sendall(command.encode() + b"\x1a")
    data = bytearray()
    while not data.endswith(b"\x1a"):
        block = sock.recv(4096)
        if not block:
            raise ConnectionError("OpenOCD 已断开")
        data.extend(block)
    return data[:-1].decode().strip()


def run(args):
    symbols = subprocess.check_output(["arm-none-eabi-nm", "-C", elf], text=True).splitlines()
    base = int(next(line.split()[0] for line in symbols if line.endswith("::test")), 16)
    with socket.create_connection(("localhost", 6667), timeout=8) as sock:
        def cmd(command):
            return request(sock, command)
        if cmd("set pdb_bench") != elf:
            raise RuntimeError("请在 PDB 目录启动 make bench")
        address = args.baud if args.op == "probe" else args.address
        stride = 10 if args.op == "move" else args.stride
        params = f"{args.id} {address} {args.length} {args.hz} {args.count} {stride} 0"
        cmd(f"write_memory {base+4} 32 {{{params}}}")
        cmd(f"mww {base} {ops[args.op]}")
        while cmd(f"read_memory {base+28} 32 1") != "0x1":
            time.sleep(0.1)
        path = Path("build/bench.bin")
        path.unlink(missing_ok=True)
        cmd(f"dump_image {path} {base} 1792")
        buf = path.read_bytes()
    v = struct.unpack_from("<30I8i22I", buf)
    print(f"结果 {v[8]} 状态 {v[9]} 成功 {v[10]} 失败 {v[11]} 跳过 {v[12]} 变化 {v[13]}")
    if args.op in ("ping", "feedback", "sync", "changes") and v[10]:
        print(f"发起到末包 RX DMA TC 平均 {v[20]/v[10]/64:.2f} µs，峰值 {v[21]/64:.2f} µs")
        print("DMA TC 时 DE 高、USART TC 时 DE 低", *struct.unpack_from("<II", buf, 272))
    if args.op == "read":
        print(buf[272:272+args.length].hex(" "))
    if args.op == "probe" and v[10]:
        print("ID", buf[272])
    if v[19]:
        print("末帧", *struct.unpack_from("<I4fh4B3h", buf, 240))
    print("原始统计与轨迹", path)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("op", choices=ops)
    p.add_argument("--id", type=int, default=1)
    p.add_argument("--baud", type=int, choices=(1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400), default=1000000)
    p.add_argument("--address", type=int, default=0)
    p.add_argument("--length", type=int, default=71)
    p.add_argument("--count", type=int, default=1)
    p.add_argument("--hz", type=int, default=0, help="0 为上一笔完成后立即发起")
    p.add_argument("--stride", type=int, default=0)
    args = p.parse_args()
    if not 0 <= args.id <= 253:
        p.error("请指定单播 ID 0…253")
    if args.op in ("set-id", "mode0", "off", "move", "probe") and (args.count != 1 or args.hz):
        p.error("配置、动作和识别仅单次执行")
    if args.op == "set-id" and not 1 <= args.address <= 253:
        p.error("用 --address 指定新 ID 1…253")
    run(args)
