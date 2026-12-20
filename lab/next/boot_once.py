"""生成串口人工调用的独立脚本，不写设备，不改 bootcmd。"""

import os
import shutil
import subprocess
from pathlib import Path

os.umask(0o077)
p = Path("build") / os.getenv("RT_OUT", "next/rt")
src = (p / "stock.cmd").read_text()
prefix = src[: src.index("load ${devtype} ${devnum} ${ramdisk_addr_r}")]
# 使用现板 DTB 与相同的四个 overlay 预合并。仅保留 stock 的环境、root、控制台参数。
shutil.copyfile("build/overlay/dtb/allwinner/merged-lab.dtb", p / "board.rt.dtb")
body = (
    prefix
    + """
if load ${devtype} ${devnum} ${ramdisk_addr_r} ${prefix}lab-rt/uInitrd.rt &&
   load ${devtype} ${devnum} ${kernel_addr_r} ${prefix}lab-rt/uImage.rt &&
   load ${devtype} ${devnum} ${fdt_addr_r} ${prefix}lab-rt/board.rt.dtb; then
    fdt addr ${fdt_addr_r}
    fdt resize 65536
    bootm ${kernel_addr_r} ${ramdisk_addr_r} ${fdt_addr_r}
fi
echo "RT trial failed; returning to console"
"""
)
assert all(
    x not in body for x in ["saveenv", "env save", "mmc write", "boot.scr", "/dev/mmc"]
)
(p / "trial.cmd").write_text(body)
mk = shutil.which("mkimage") or "build/next/ub/usr/bin/mkimage"
subprocess.run(
    [
        mk,
        "-A",
        "arm",
        "-T",
        "script",
        "-C",
        "none",
        "-n",
        "DuckBuddy manual RT trial",
        "-d",
        str(p / "trial.cmd"),
        str(p / "trial.scr"),
    ],
    check=True,
)
for name in ("uImage.rt", "uInitrd.rt", "trial.scr"):
    subprocess.run([mk, "-l", str(p / name)], check=True)
