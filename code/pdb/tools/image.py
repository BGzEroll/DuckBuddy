import argparse
import hashlib
import struct
import zlib
from pathlib import Path

layout = Path(__file__).with_name("layout.h")
if not layout.exists():
    layout = layout.parents[2] / "protocol/layout.h"
constants = {
    k: int(v, 0)
    for _, k, v in (
        line.split()
        for line in layout.read_text().splitlines()
        if line.startswith("#define PDB_")
    )
}
base, app, info, page, tag, stack, ram, offset, commit = (
    constants["PDB_" + k]
    for k in (
        "FLASH",
        "APP",
        "INFO",
        "PAGE",
        "MARK",
        "STACK",
        "SRAM",
        "TAG_OFFSET",
        "COMMIT",
    )
)
record_size = struct.calcsize("<4IQ")


def check(data):
    if not offset + 12 <= len(data) <= info - app:
        raise ValueError("APP length")
    sp, pc = struct.unpack_from("<II", data)
    if not (
        ram < sp <= stack
        and sp % 8 == 0
        and pc & 1
        and app + offset + 12 <= pc < app + len(data)
    ):
        raise ValueError("APP vectors")
    if struct.unpack_from("<II", data, offset) != (tag, app):
        raise ValueError("APP target")
    return {
        "board": tag,
        "address": app,
        "size": len(data),
        "crc": zlib.crc32(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "build": struct.unpack_from("<I", data, offset + 8)[0],
    }


def factory(boot, data):
    metadata = check(data)
    sp, pc = struct.unpack_from("<II", boot)
    if (
        len(boot) > app - base
        or sp != stack
        or not (pc & 1 and base < pc < base + len(boot))
    ):
        raise ValueError("Boot vectors or length")
    record = struct.pack("<III", tag, len(data), metadata["crc"])
    record += struct.pack("<IQ", zlib.crc32(record), commit)
    return (
        boot.ljust(app - base, b"\xff")
        + data.ljust(info - app, b"\xff")
        + record.ljust(page, b"\xff")
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("path", type=Path)
    p.add_argument("--verify", action="store_true")
    args = p.parse_args()
    if args.path.is_file():
        print(check(args.path.read_bytes()))
    else:
        dest = args.path / "factory.bin"
        data = factory(
            (args.path / "boot.bin").read_bytes(), (args.path / "pdb.bin").read_bytes()
        )
        if not args.verify:
            dest.write_bytes(data)
        if dest.read_bytes() != data:
            raise ValueError("factory mismatch")
