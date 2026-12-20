import sys

from next.gpu.test import execute

if "rounding" not in sys.argv:
    execute("bench-cl-repeat", "taskset -c 6 next/bench cl", 90)
    execute(
        "bench-cl-noopt",
        "env CLFLAGS=-cl-opt-disable taskset -c 6 next/bench cl f16",
        45,
    )
execute("bench-cl-rtz", "env CHECK_RTZ=1 taskset -c 6 next/bench cl f16", 45)
execute("bench-cl-rte", "env CLFLAGS=-DEXPLICIT_RTE taskset -c 6 next/bench cl f16", 90)
