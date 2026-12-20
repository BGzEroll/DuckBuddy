from suite import D, changes, irq_counts, monitor, settings

with (
    settings(perf=True),
    monitor("inference") as (launch, wait),
    open(D / "inference-irq.txt", "w") as f,
):

    def one(cmd, name):
        before = irq_counts()
        p = launch(cmd, name + ".csv")
        wait(p, 30)
        print(name, changes(before), file=f, flush=True)

    for m in ["mlp", "cnn", "stand"]:
        base = "build/models/" + m
        for core, threads in [("4", 1), ("7", 1), ("6,7", 2)]:
            one(
                f"taskset -c {core} build/ort {base}.onnx {base} {threads} 1024",
                f"ort-{m}-{core}",
            )
        for kind in ["uint8", "fp16", "int16"]:
            for mode in (0, 1):
                one(
                    f"taskset -c 7 build/vip {base}-{kind}.nb {base} {mode} 1024",
                    f"vip-{m}-{kind}-{mode}",
                )
    for name, path in [
        ("two", "/opt/vpm_run/network_binary.nb"),
        ("yolo", "/opt/yolov5/model/yolov5.nb"),
    ]:
        one(f"build/vip {path} - 0 128", "vip-" + name)
