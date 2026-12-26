"""Worst-case header screening for the specific migration bursts, not a scope trace."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "servo_migration"))
from migrate import frame


def screen(buf, ratio):
    # UART falling edges. Check every possible starting edge, even if the
    # receiver might be busy. Two FF bytes need two valid stop samples.
    bits = (
        [1]
        + [bit for x in buf for bit in [0] + [(x >> k) & 1 for k in range(8)] + [1]]
        + [1] * 24
    )
    edges = [i for i in range(1, len(bits)) if bits[i - 1] and not bits[i]]
    for error in range(-40, 41, 2):
        step = ratio * (1000 + error) / 1000
        for phase in (0, 1 / 16, 2 / 16):
            previous = None
            for i in edges:
                if all(bits[int(i + (k + 0.5 + phase) * step)] for k in range(1, 10)):
                    if previous and i - previous >= 9.4 * step:
                        return False
                    previous = i
                elif previous and i - previous >= 9.4 * step:
                    previous = None
    return True


if __name__ == "__main__":
    for rate in (0, 1):
        for i in range(10, 25):
            for op in [(2, 0, 56), (2, 40, 1), (3, 55, rate)] + (
                [] if rate else [(3, 6, 1)]
            ):
                b = frame(i, *op)
                assert screen(b, 0.5 if rate else 2), b.hex()
    print("mixed request header screening OK")
