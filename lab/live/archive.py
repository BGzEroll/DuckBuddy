"""只归档实验数字和原始 SDK 提示。不会将二进制缓冲、设备地址或用户目录收入 Git。"""

import io
import re
import sys
import tarfile
from pathlib import Path

folder = Path(sys.argv[1])
output = Path("results/cam2")
output.mkdir(parents=True, exist_ok=True)
with tarfile.open(output / "raw.tar.xz", "w:xz", preset=4) as t:
    for p in sorted(folder.rglob("*")):
        if not p.is_file() or p.suffix not in {
            ".csv",
            ".frames",
            ".imu",
            ".irq",
            ".rt",
            ".status",
            ".udp",
            ".nsi",
            ".tof",
            ".txt",
            ".log",
            ".idle",
            ".store",
        }:
            continue
        s = p.read_text()
        if p.suffix == ".log":
            s = (
                "\n".join(
                    l
                    for l in s.splitlines()
                    if l.startswith(
                        ("[ISP", "seq=", "Recording raw", "overrun", "[h264")
                    )
                    or re.match(r"^\d+\.\d+ taskset", l)
                )
                + "\n"
            )
        s = "\n".join(l.rstrip() for l in s.splitlines())
        s = re.sub(r"0x[0-9a-fA-F]{8,16}", "<ptr>", s)
        if re.search(
            r"192\.168\.|/home/|@.*\.com|passwd|password|([0-9a-f]{2}:){5}[0-9a-f]{2}",
            s,
            re.IGNORECASE,
        ):
            raise ValueError(p)
        b = (s + "\n").encode() if s else b""
        item = tarfile.TarInfo(str(p.relative_to(folder)))
        item.size = len(b)
        t.addfile(item, io.BytesIO(b))
