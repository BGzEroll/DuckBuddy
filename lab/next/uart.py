import sys
from pathlib import Path

from suite import monitor, read, settings

tag, irq_cpu, caller, hz, count, chunk, governor = sys.argv[1:]
num = next(
    row.split(":")[0].strip()
    for row in Path("/proc/interrupts").read_text().splitlines()
    if row.endswith("pdb-uart7")
)
aff = Path("/proc/irq") / num / "smp_affinity_list"
with settings(governor == "perf"), monitor("uart-" + tag) as (launch, wait):
    old = read(aff)
    try:
        aff.write_text(irq_cpu)
        p = launch(
            f"taskset -c {caller} chrt -f 50 next/serial {hz} {count} {chunk}",
            f"../next/data/{tag}.uart",
        )
        wait(p, int(count) / int(hz) + 6)
    finally:
        aff.write_text(old)
