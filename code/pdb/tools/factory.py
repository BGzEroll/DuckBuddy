"""Compare the SWD readback to the verified factory image. Write AppInfo last."""

import sys
from pathlib import Path

import image

folder = Path(sys.argv[1])
old = (folder / "readback.bin").read_bytes()
new = image.factory(
    (folder / "boot.bin").read_bytes(), (folder / "pdb.bin").read_bytes()
)
if len(old) != len(new) or new != (folder / "factory.bin").read_bytes():
    raise ValueError("readback or factory")

page = image.page
last = (image.info - image.base) // page
if old != new:
    print(f"flash erase_sector 0 {last} {last}")
    for i in range(last + 1):
        start = i * page
        block = new[start : start + page]
        if i != last:
            if block == old[start : start + page]:
                continue
            print(f"flash erase_sector 0 {i} {i}")
        if block == b"\xff" * page:
            continue
        name = folder / f"page{i}.bin"
        name.write_bytes(block[: image.record_size] if i == last else block)
        print(f"flash write_image {name} {image.base + start:#x} bin")
print(f"verify_image {folder}/factory.bin {image.base:#x} bin")
