"""仅报告 NV12 最后八个色度行统计，不保留像素。"""

import struct
import subprocess
import sys

import numpy as np

raw = subprocess.check_output(
    [sys.argv[1], "--dev", "/dev/video8", "--nv12", "--frames", "3", "--every", "8"],
    stderr=subprocess.DEVNULL,
    timeout=9,
)
h = struct.Struct("<4sIIIqII")
p = 0
print("width,height,seq,uv_tail_mean,uv_tail_zero_pct")
for _ in range(3):
    magic, w, height, seq, *_ = h.unpack_from(raw, p)
    assert (magic, w, height) == (b"DCNV", 1920, 1080)
    p += h.size + w * height * 3 // 2
    bottom = np.frombuffer(raw[p - w * 8 : p], np.uint8)
    print(
        w,
        height,
        seq,
        round(bottom.mean(), 3),
        round(100 * (bottom == 0).mean(), 3),
        sep=",",
    )
assert p == len(raw)
