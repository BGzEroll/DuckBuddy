import time

from suite import D, changes, irq_counts, monitor, settings

# 对比无检测、限帧检测和不限速检测的 NPU 竞争，CPU 仅运行模拟输入的离线策略。
with settings(True), open(D / "queue-irq.txt", "w") as f:
    for name, rate in [("alone", None), ("fps10", 10), ("fps30", 30), ("unlimited", 0)]:
        tag = "queue-" + name
        with monitor(tag) as (launch, wait):
            before = irq_counts()
            if rate is not None:
                arg = f" {rate}" if rate else ""
                y = launch(
                    "taskset -c 5 build/vip /opt/yolov5/model/yolov5.nb - 1 -9" + arg,
                    tag + "-yolo.txt",
                )
                time.sleep(0.4)
            p = launch(
                "taskset -c 7 build/vip build/models/stand-int16.nb build/models/stand 1 -8 100",
                tag + "-stand.txt",
            )
            wait(p, 12)
            if rate is not None:
                wait(y, 4)
            print(name, changes(before), file=f, flush=True)
