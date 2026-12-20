import sys

from live.bench import camera, measure

for arg in sys.argv[1:]:
    name, core, mode, n = arg.split(":")
    with measure(name, True, True) as (launch, wait):
        wait(
            launch(camera(core, 1920, 1080, 30, n, 30, mode), name + ".frames"),
            int(n) / 12 + 5,
        )
