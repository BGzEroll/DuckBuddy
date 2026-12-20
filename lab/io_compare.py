import contextlib
import struct

from suite import D, Path, monitor, period, read, settings

irq = next(
    x.split(":")[0].strip()
    for x in Path("/proc/interrupts").read_text().splitlines()
    if x.strip().endswith(" mmc1")
)
p = Path("/proc/irq") / irq
aff = p / "smp_affinity_list"
with open(D / "io-affinity.txt", "w") as f:
    for idx, (perf, qos, move) in enumerate(
        [
            (False, False, False),
            (True, False, False),
            (False, True, False),
            (True, True, True),
            (True, True, False),
            (False, False, False),
        ]
    ):
        tag = f"sd{idx}"
        with (
            settings(perf),
            monitor(tag) as run,
            open("/dev/cpu_dma_latency", "wb", buffering=0)
            if qos
            else contextlib.nullcontext() as pm,
        ):
            if qos:
                pm.write(struct.pack("i", 0))
            old = read(aff)
            try:
                if move:
                    aff.write_text("2")
                print(
                    tag,
                    perf,
                    qos,
                    irq,
                    read(p / "effective_affinity_list"),
                    file=f,
                    flush=True,
                )
                load = run[0]("taskset -c 3 build/store read")
                period(run, tag, 7, 1000, 12)
                assert load.poll() is None
            finally:
                if move:
                    aff.write_text(old)
