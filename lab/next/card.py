"""限量日志写与 O_DIRECT 随机读。文件由本进程独占创建。"""

import mmap
import os
import random
import sys
import tempfile
import time

rng = random.Random(733)
with tempfile.NamedTemporaryFile(dir="/var/tmp", prefix="duck-io-") as f:
    block = bytes(range(256)) * 256
    for _ in range(256):
        f.write(block)
    f.flush()
    os.fdatasync(f.fileno())
    fd = os.open(f.name, os.O_RDONLY | os.O_DIRECT)
    buf = mmap.mmap(-1, len(block))
    print("ns,read_us,write_sync_us")
    start = time.monotonic()
    for i in range(10 * int(sys.argv[1])):
        time.sleep(max(0, start + i / 10 - time.monotonic()))
        t = time.monotonic_ns()
        if os.preadv(fd, [buf], rng.randrange(256) * len(block)) != len(block):
            raise OSError("read")
        u = time.monotonic_ns()
        if i % 30 == 0:
            f.write(block)
            f.flush()
            os.fdatasync(f.fileno())
        print(
            t,
            (u - t) // 1000,
            (time.monotonic_ns() - u) // 1000 if i % 30 == 0 else 0,
            sep=",",
        )
    os.close(fd)
