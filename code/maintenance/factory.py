"""Generate OpenOCD commands. Compare pages against a fresh readback, commit info last."""

import sys
from pathlib import Path

import image

path = Path(sys.argv[1])
old = (path / "readback.bin").read_bytes()
new = (path / "factory.bin").read_bytes()
if len(old) != len(new) or new != image.factory(
    (path / "boot.bin").read_bytes(), (path / "pdb.bin").read_bytes()
):
    raise ValueError("readback or factory")
changed = [
    i
    for i in range(32)
    if old[i * 2048 : i * 2048 + 2048] != new[i * 2048 : i * 2048 + 2048]
]
if changed:
    print("flash erase_sector 0 31 31")
    for i in sorted(set(changed + [31])):
        block = new[i * 2048 : i * 2048 + 2048]
        if i != 31:
            print(f"flash erase_sector 0 {i} {i}")
        if block == b"\xff" * 2048:
            continue
        name = path / f"page{i}.bin"
        name.write_bytes(block[:24] if i == 31 else block)
        print(f"flash write_image {name} {image.base + i * 2048:#x} bin")
print(f"verify_image {path}/factory.bin 0x08000000 bin")
