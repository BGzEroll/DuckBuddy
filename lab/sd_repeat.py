"""交叉改变读盘任务位置，区分阻塞 I/O 和同核竞争。"""

from suite import D, Path, monitor, period, read, settings

irq = next(
    x.split(":")[0].strip()
    for x in Path("/proc/interrupts").read_text().splitlines()
    if x.strip().endswith(" mmc1")
)
with open(D / "placement.txt", "w") as log:
    for idx, mask in enumerate(["7", "3", "0-7", "3", "7", "0-7"]):
        tag = "place" + str(idx)
        with settings(False), monitor(tag) as run:
            job = run[0](f"taskset -c {mask} build/store read")
            period(run, tag, 7, 1000, 10)
            print(
                tag,
                mask,
                read(Path("/proc/irq") / irq / "effective_affinity_list"),
                read(Path(f"/proc/{job.pid}/stat")).split()[38],
                file=log,
                flush=True,
            )
