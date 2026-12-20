"""从只含数值日志的测试目录归档。排除用户名、网络和设备地址及供应商调试指针。"""

import io
import re
import sys
import tarfile
from pathlib import Path

source = Path(sys.argv[1])
dest = Path("results/deep")
dest.mkdir(parents=True, exist_ok=True)


def clean(p):
    s = p.read_text()
    if p.suffix == ".log":
        s = "\n".join(
            x
            for x in s.splitlines()
            if re.match(
                r"^(?:\d+\.\d+ |seq=|test=|f16 input=|PRIME import|SDIO retune warning|\[ISP_ERR|\[ISP_WARN|# |[A-Za-z]*[uo]verrun|underrun|Recording raw|Playing raw|.*rc=|.*error:|.* failed|.*Error:)",
                x,
            )
        )
    s = (
        re.sub(r"\b(?:\d{1,3}\.){3}\d{1,3}\b", "<endpoint>", s)
        if "192.168." in s
        else s
    )
    s = re.sub(r"0x[0-9a-fA-F]{9,16}", "<ptr>", s)
    s = re.sub(r"/home/[^/\s]+/", "~/+", s)
    s = re.sub(r"\x1b\[[0-9;]*m", "", s)
    if re.search(
        r"192\.168\.|/home/|@[^\s]*\.com|passwd|password|([0-9a-f]{2}:){5}[0-9a-f]{2}|\bPRIVATE KEY\b",
        s,
        re.IGNORECASE,
    ):
        raise ValueError(p)
    return s.encode()


with tarfile.open(dest / "raw.tar.xz", "w:xz", preset=2) as tar:
    for p in sorted(source.rglob("*")):
        if not p.is_file():
            continue
        if p.name not in (
            "frames",
            "period",
            "net",
            "uart",
            "tof",
            "sd",
            "nsi",
        ) and p.suffix not in (
            ".txt",
            ".irq",
            ".log",
            ".json",
            ".csv",
            ".frames",
            ".tof",
            ".code",
            ".result",
            ".model",
            ".large",
            ".small",
            ".uart",
            ".rt",
        ):
            raise ValueError(p)
        data = clean(p)
        info = tarfile.TarInfo(str(p.relative_to(source)))
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
