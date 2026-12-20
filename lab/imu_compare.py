from suite import Path, monitor, read, settings

irq = next(
    x.split(":")[0].strip()
    for x in Path("/proc/interrupts").read_text().splitlines()
    if x.strip().endswith(" pdb-uart7")
)
p = Path("/proc/irq") / irq / "smp_affinity_list"
with settings(True), monitor("imucompare") as (launch, wait):
    old = read(p)
    try:
        p.write_text("6")
        for hz in (200, 500, 0):
            wait(
                launch(
                    f"taskset -c 7 chrt -f 50 build/imu {hz} 2000", f"imu-irq6-{hz}.csv"
                ),
                15,
            )
    finally:
        p.write_text(old)
