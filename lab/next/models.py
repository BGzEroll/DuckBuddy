"""板上只跑公开样张、合成验证集。"""

import sys

import numpy as np
from PIL import Image

from live.bench import measure


def dog():
    im = Image.open("/opt/yolov5/input_data/dog.jpg").convert("RGB")
    im.thumbnail((640, 640))
    bg = Image.new("RGB", (640, 640), (114, 114, 114))
    bg.paste(im, ((640 - im.width) // 2, (640 - im.height) // 2))
    sys.stdout.buffer.write(np.asarray(bg).transpose(2, 0, 1).copy().tobytes())


if __name__ == "__main__":
    if len(sys.argv) > 1:
        dog()
        sys.exit()
    path = "next/edges"
    for model in ["edges", "split"]:
        for kind in ["uint8", "int16", "fp16", "cpu"]:
            name = f"{model}-{kind}"
            binary = f"{path}/{name}.nb"
            if kind == "cpu":
                cmd = f"build/ort {path}/{model}.onnx {path}/edges 1 128"
            else:
                cmd = f"build/vip {binary} {path}/edges 1 128"
            with measure(name) as (launch, wait):
                wait(launch("taskset -c 6 " + cmd, name + ".model"), 20)
    with measure("contend") as (launch, wait):
        large = launch(
            "taskset -c 5 build/vip /opt/yolov5/model/yolov5.nb - 1 -7", "contend.large"
        )
        small = launch(
            "taskset -c 6 build/vip next/edges/edges-uint8.nb next/edges/edges 1 -6 50",
            "contend.small",
        )
        wait(small, 12)
        wait(large, 4)
