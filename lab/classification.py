import shutil
from pathlib import Path

import numpy as np
from PIL import Image

root = Path("build/modelzoo/examples")
for model in ("lenet", "resnet50"):
    path = root / model
    shutil.copy(path / "model/v3" / (model + ".nb"), "build/")
    if model == "lenet":
        shutil.copy(path / "input_data/lenet.dat", "build/")
    else:
        x = np.asarray(Image.open(path / "input_data/dog_224_224.jpg").convert("RGB"))
        x.transpose(2, 0, 1).tofile("build/resnet50.dat")
    Path("build", model + ".txt").write_text(
        f"[network]\n./{model}.nb\n[input]\n./{model}.dat\n"
    )
