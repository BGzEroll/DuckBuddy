#!/usr/bin/env python3
"""配合 make fleet。ID 从 100 倒序。只有 read 完全只读，move 会使能并往返，仅供空载测试。"""
import argparse
import json
import socket
import struct
import subprocess
import time
from bench import request

ELF = "build/imu-profile-6400x3-ha1-load0-d32-b3.elf"
JOBS = ("read", "write", "both", "move")
FIELDS = """
command count address width hz ms done errors skipped reads writes start elapsed last early result
read rmax write wmax publish pmax first fmax span smax gap gmax jitter jmax turn tmax
start_tx dma_end tx_end end uart_count uart_cycles uart_peak dma_count dma_cycles dma_peak
timer_count timer_cycles timer_peak rx_count rx_cycles rx_peak transactions parse_cycles parse_peak
echoes pevent published mask minimum_voltage peak_current
""".split()


def run(job, count=15, address=56, width=15, hz=0, ms=1300):
    if job == "move":
        ms, address, width = 1350, 56, 15
    symbols = subprocess.check_output(["arm-none-eabi-nm", "-CS", ELF], text=True)
    addr, size = next(line.split()[:2] for line in symbols.splitlines() if line.endswith("::report"))
    base = int(addr, 16)
    with socket.create_connection(("localhost", 6667), timeout=8) as sock:
        def cmd(command):
            return request(sock, command)
        if cmd("set pdb_fleet") != ELF:
            raise RuntimeError("请在 PDB 目录启动 make fleet")
        cmd(f"write_memory {base+4} 32 {{{count} {address} {width} {hz} {ms} 0}}")
        cmd(f"mww {base} {JOBS.index(job)+1}")
        time.sleep(ms/1000)
        deadline = time.monotonic() + 3
        while cmd(f"read_memory {base+24} 32 1") != "0x1":
            if time.monotonic() > deadline:
                raise TimeoutError("台架未完成，请核对卸力状态")
            time.sleep(0.05)
        buf = bytes(int(x, 0) for x in cmd(f"read_memory {base} 8 {int(size,16)}").split())
    head = struct.Struct(f"<{len(FIELDS)}I")
    result = dict(zip(FIELDS, head.unpack_from(buf)), job=job)
    for i, key in enumerate(("home", "far", "end_pos")):
        result[key] = struct.unpack_from("<15h", buf, head.size+30*i)[:count]
    result["stamps"] = struct.unpack_from("<15I", buf, head.size+92)[:count]
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("job", choices=JOBS)
    p.add_argument("--count", type=int, default=15)
    p.add_argument("--address", type=int, default=56)
    p.add_argument("--width", type=int, default=15)
    p.add_argument("--hz", type=int, default=0)
    p.add_argument("--ms", type=int, default=1300)
    args = p.parse_args()
    r = run(**vars(args))
    print(json.dumps(r))
    if r["errors"] or (args.job != "read" and r["mask"] != (1 << args.count)-1):
        raise SystemExit(1)
