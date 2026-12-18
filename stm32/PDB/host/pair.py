#!/usr/bin/env python3
"""配合 make pair。仅 move 会使 ID 1、2 上力并往返，限空载无遮挡台架。"""
import argparse
import json
from pathlib import Path
import socket
import struct
import subprocess
import time

from bench import request

ELF = "build/imu-profile-6400x3-ha1-load0-d32-b2-s1-1000-n2-w500.elf"
OPS = {"single": 1, "sync1": 2, "free": 3, "read": 4, "move": 5}
POLICIES = ("stream", "split", "batch")
FIELDS = """
cmd hz write_hz ms policy done errors reads writes miss_r miss_w start elapsed
duration dmax foreground fmax spacing smax lead lmax write_time wmax follow followmax
period_error errmax follow_count prev_start rx_early total_wait gaps points
start_tx dma_end tx_end end uart_count uart_cycles uart_peak dma_count dma_cycles
dma_peak timer_count timer_cycles timer_peak rx_count rx_cycles rx_peak
transactions parse_cycles parse_peak echoes pevent published slices overlapped first_done stop_flags
""".split()


def decode(data):
    header = struct.Struct(f"<{len(FIELDS)}I")
    result = dict(zip(FIELDS, header.unpack_from(data)))
    tail = data[header.size:]
    if result["points"]:
        # 相对时间 ms、实际位置 1/2、目标位置 1/2
        result["path"] = list(struct.iter_unpack("<I4h", tail))[:result["points"]]
    else:
        # 前 160 组的通信、发布、两包间距，单位为 64 MHz 周期
        result["dist"] = list(struct.iter_unpack("<3H", tail))[:result["reads"]]
    return result


def run(args):
    symbols = subprocess.check_output(["arm-none-eabi-nm", "-CS", ELF], text=True)
    addr, size = next(line.split()[:2] for line in symbols.splitlines() if line.endswith("::run"))
    base = int(addr, 16)
    op = OPS[args.op]
    read = args.read_hz if op >= 4 else 0
    write = args.write_hz if op == 5 else 0
    ms = 2480 if op == 5 else args.ms
    params = f"{read} {write} {ms} {POLICIES.index(args.policy)} 0"
    path = Path("build/pair.bin")
    with socket.create_connection(("localhost", 6667), timeout=8) as sock:
        def cmd(command):
            return request(sock, command)
        if cmd("set pdb_pair") != ELF:
            raise RuntimeError("请在 PDB 目录启动 make pair")
        cmd(f"write_memory {base+4} 32 {{{params}}}")
        cmd(f"mww {base} {op}")
        time.sleep(ms / 1000)
        deadline = time.monotonic() + 3
        while cmd(f"read_memory {base+20} 32 1") != "0x1":
            if time.monotonic() > deadline:
                raise TimeoutError("台架未结束，请检查通信和卸力状态")
            time.sleep(0.1)
        path.unlink(missing_ok=True)
        cmd(f"dump_image {path} {base} {int(size, 16)}")
    r = decode(path.read_bytes())
    path.with_suffix(".json").write_text(json.dumps(r))
    print(f"成功读/写 {r['reads']}/{r['writes']}，合并周期 {r['miss_r']}/{r['miss_w']}，错误 {r['errors']}")
    if r["reads"]:
        print(f"完整组 {r['reads']*64e6/r['elapsed']:.1f} Hz，通信 {r['duration']/r['reads']/64:.2f} µs，"
              f"至发布 {r['foreground']/r['reads']/64:.2f} µs，首包提前解析 {r['rx_early']} 次")
    if op == 5:
        print(f"逐只读回卸力位图 {r['stop_flags']}，两只均确认应为 3")
    if r["errors"] or (op == 5 and r["stop_flags"] != 3):
        raise SystemExit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("op", choices=OPS)
    parser.add_argument("--read-hz", type=int, default=1000)
    parser.add_argument("--write-hz", type=int, default=500)
    parser.add_argument("--ms", type=int, default=1300, help="只读测试时长，动作固定 2480 ms")
    parser.add_argument("--policy", choices=POLICIES, default="stream")
    args = parser.parse_args()
    if not 50 <= args.read_hz <= 3000 or not 50 <= args.write_hz <= 3000 or not 100 <= args.ms <= 30000:
        parser.error("台架频率范围 50…3000 Hz，计数窗口 100…30000 ms")
    run(args)
