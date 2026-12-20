"""仅在 Debian 离线重组同镜像启动文件，不写板上分区。"""

import gzip
import hashlib
import os
import shutil
import struct
import subprocess
import tempfile
import zlib
from pathlib import Path

os.umask(0o077)
work = Path("build") / os.getenv("RT_OUT", "next/rt")
work.mkdir(exist_ok=True, parents=True)
stage = Path("build/stage")
kernel = Path("build") / os.getenv("RT_TREE", "bsp")
version = (kernel / "include/config/kernel.release").read_text().strip()
assert "rt58-duck-" in version
old = "6.6.98-sun60iw2"
new = stage / "lib/modules" / version


def run(*cmd):
    return subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT).strip()


def crc(b):
    return zlib.crc32(b) & 0xFFFFFFFF


def check(b, kind):
    assert b[:4] == bytes.fromhex("27051956") and b[28:31] == bytes([5, 2, kind])
    assert crc(b[:4] + bytes(4) + b[8:64]) == int.from_bytes(b[4:8], "big")
    if len(b) > 64:
        assert len(b) == 64 + int.from_bytes(b[12:16], "big")
        assert crc(b[64:]) == int.from_bytes(b[24:28], "big")


def wrap(header, payload, name):
    h = bytearray(header[:64])
    h[12:16] = struct.pack(">I", len(payload))
    h[24:28] = struct.pack(">I", crc(payload))
    h[32:] = name.encode().ljust(32, b"\0")
    h[4:8] = bytes(4)
    h[4:8] = struct.pack(">I", crc(h))
    return bytes(h) + payload


# 直接保留原归档 inode、权限、链接、设备号和顺序，换入同名模块及其索引。
def unpack(buf):
    cursor = 0
    while cursor < len(buf):
        header = buf[cursor : cursor + 110]
        assert header[:6] == b"070701"
        length = int(header[54:62], 16)
        n = int(header[94:102], 16)
        name = buf[cursor + 110 : cursor + 109 + n].decode()
        cursor = (cursor + 110 + n + 3) & ~3
        data = buf[cursor : cursor + length]
        cursor = (cursor + length + 3) & ~3
        yield header, name, data
        if name == "TRAILER!!!":
            assert not any(buf[cursor:])
            return


def pack(rows):
    buf = bytearray()
    for h, name, body in rows:
        b = name.encode() + b"\0"
        head = bytearray(h)
        head[54:62] = b"%08x" % len(body)
        head[94:102] = b"%08x" % len(b)
        buf.extend(head + b)
        buf.extend(bytes(-len(buf) % 4))
        buf.extend(body)
        buf.extend(bytes(-len(buf) % 4))
    buf.extend(bytes(-len(buf) % 512))
    return bytes(buf)


def assemble():
    stock = (work / "stock.ub").read_bytes()
    kh = (work / "kernel.header").read_bytes()
    check(stock, 3)
    check(kh, 2)
    assert kh[31] == 0 and stock[31] == 1
    assert int.from_bytes(kh[16:20], "big") == 0x41000000
    rows = list(unpack(gzip.decompress(stock[64:])))
    assert any(name == "init" for _, name, _ in rows)
    mods = [name.split(old + "/")[1] for _, name, _ in rows if name.endswith(".ko")]
    print("kernel", version, "initramfs modules", len(mods))
    with tempfile.TemporaryDirectory(dir=work) as tmp:
        tree = Path(tmp) / "lib/modules" / version
        for name in mods + ["modules.builtin", "modules.builtin.modinfo"]:
            (tree / name).parent.mkdir(exist_ok=True, parents=True)
            shutil.copyfile(new / name, tree / name)
        (tree / "modules.order").write_text("".join(name + "\n" for name in mods))
        errors = run(
            "/usr/sbin/depmod",
            "-b",
            tmp,
            "-e",
            "-F",
            str(kernel / "System.map"),
            version,
        )
        assert not errors, errors
        replaced = []
        for h, name, content in rows:
            if old + "/" in name and content:
                path = name.split(old + "/")[1]
                content = (tree / path).read_bytes()
                if path.endswith(".ko"):
                    magic = run("/usr/sbin/modinfo", "-F", "vermagic", str(tree / path))
                    assert magic.startswith(version + " ") and "preempt_rt" in magic
                    print(path, magic)
            replaced.append((h, name.replace(old, version), content))
        init = pack(replaced)
    assert old.encode() not in init
    image = (kernel / "arch/arm64/boot/Image").read_bytes()
    assert image[56:60] == b"ARM\x64"
    files = {
        "uImage.rt": wrap(kh, image, "A733 RT58 lab"),
        "uInitrd.rt": wrap(stock, gzip.compress(init, mtime=0), "RT58 initramfs"),
    }
    for name, data in files.items():
        check(data, 2 if "Image" in name else 3)
        (work / name).write_bytes(data)
        print(name, len(data), hashlib.sha256(data).hexdigest())
    entries = list(unpack(gzip.decompress(files["uInitrd.rt"][64:])))
    assert len(entries) == len(rows)
    assert all(a[2] == b[2] for a, b in zip(entries, rows) if old not in b[1])
    print("entries", len(entries), "non-module payloads unchanged")
    for mod in [
        "aic8800_fdrv",
        "pvrsrvkm",
        "uhid",
        "vipcore",
        "vin_v4l2",
        "imx219",
        "pdb_uart",
        "sunxi_ve",
        "g2d_sunxi",
        "snd_soc_tlv320aic3x_i2c",
    ]:
        deps = run(
            "/usr/sbin/modprobe",
            "-d",
            str(stage.resolve()),
            "-S",
            version,
            "--show-depends",
            mod,
        )
        print("module", mod, "dependency lines", len(deps.splitlines()))


if __name__ == "__main__":
    assemble()
