"""在板上以 root 运行。测试数据留在当前目录下的 data。"""

import contextlib
import os
import signal
import subprocess as sp
import sys
import time
from pathlib import Path

D = Path("data")
D.mkdir(exist_ok=True)
freq = sorted(Path("/sys/devices/system/cpu/cpufreq").glob("policy*"))
dev = sorted(Path("/sys/class/devfreq").glob("*"))
zones = sorted(Path("/sys/class/thermal").glob("thermal_zone*"))


def read(f):
    return f.read_text().strip()


def irq_counts():
    return {
        a[-1]: sum(map(int, a[1:9]))
        for line in Path("/proc/interrupts").read_text().splitlines()
        if (a := line.split()) and a[0][:-1].isdigit()
    }


def changes(before):
    return {
        k: v - before.get(k, 0)
        for k, v in irq_counts().items()
        if v != before.get(k, 0)
        and k
        in [
            "vipcore_0",
            "cedar_dev",
            "cedar_dev_ve2",
            "5440000.g2d",
            "pvrsrvkm",
            "2512000.twi",
            "pdb-uart7",
            "pdb-e902",
        ]
    }


@contextlib.contextmanager
def settings(perf=False, move=False, cap=False):
    save = {}

    def setval(p, v):
        save[p] = read(p)
        p.write_text(v)

    try:
        if cap:
            for p in freq:
                setval(p / "scaling_max_freq", "1404000")
        if perf:
            for p in freq:
                setval(p / "scaling_governor", "performance")
        if move:
            for line in Path("/proc/interrupts").read_text().splitlines():
                if line.split()[-1] in [
                    "vipcore_0",
                    "cedar_dev",
                    "cedar_dev_ve2",
                    "pvrsrvkm",
                    "5440000.g2d",
                    "2512000.twi",
                ]:
                    p = Path("/proc/irq") / line.split(":")[0].strip()
                    setval(p / "smp_affinity_list", "2")
                    print(p, read(p / "effective_affinity_list"))
        yield
    finally:
        for p, v in reversed(save.items()):
            p.write_text(v)


@contextlib.contextmanager
def monitor(tag, observe_retune=False):
    t0 = time.monotonic()
    jobs = []
    log = open(D / (tag + ".log"), "w")  # noqa: SIM115 关闭前须等待子进程退出
    thermal = open(D / (tag + ".csv"), "w")  # noqa: SIM115 由 finally 关闭
    print(
        "elapsed",
        *[read(p / "type") for p in zones],
        *[p.name for p in freq + dev],
        "busy,total",
        sep=",",
        file=thermal,
    )
    stamp = 0
    faults = sp.Popen(["dmesg", "-W", "-l", "emerg,alert,crit,err"], stdout=sp.PIPE)
    os.set_blocking(faults.stdout.fileno(), False)

    retuned = False

    def check():
        nonlocal stamp, retuned
        t = time.monotonic()
        if t < stamp:
            return
        stamp = t + 0.5
        temp = [int(read(z / "temp")) for z in zones]
        cpu = list(
            map(int, Path("/proc/stat").read_text().splitlines()[0].split()[1:9])
        )
        print(
            round(t - t0, 3),
            *temp,
            *[read(p / "scaling_cur_freq") for p in freq],
            *[read(p / "cur_freq") for p in dev],
            sum(cpu) - cpu[3] - cpu[4],
            sum(cpu),
            sep=",",
            file=thermal,
            flush=True,
        )
        error = faults.stdout.read()
        # 4021000 是 Wi-Fi SDIO。仅记录一次已知的重调谐提示；重复、掉线或其他错误仍触发停止。
        if (
            error
            and observe_retune
            and not retuned
            and len(error.splitlines()) == 1
            and b"4021000.sdmmc" in error
            and b"wait dma hold bit clear timeout" in error
        ):
            print("SDIO retune warning", error.decode().strip(), file=log, flush=True)
            retuned = True
            error = None
        if retuned and read(Path("/sys/class/net/wlan0/operstate")) != "up":
            raise RuntimeError("Wi-Fi link down after retune")
        if error or max(temp) >= 82000:
            raise RuntimeError((temp, error))

    def launch(cmd, out=None):
        check()
        print(
            round(time.monotonic() - t0, 3),
            cmd.split(" client ")[0],
            file=log,
            flush=True,
        )
        with open(D / out, "w") if out else contextlib.nullcontext(log) as f:
            p = sp.Popen(cmd.split(), stdout=f, stderr=log, start_new_session=True)
        jobs.append(p)
        return p

    def wait(p, limit):
        end = time.monotonic() + limit
        while p.poll() is None:
            check()
            if time.monotonic() > end:
                raise TimeoutError(p.args)
            time.sleep(0.1)
        if p.returncode:
            raise RuntimeError((p.args, p.returncode))

    try:
        launch.check = check
        yield launch, wait
    finally:
        for p in jobs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        faults.terminate()
        faults.wait()
        log.close()
        thermal.close()


def period(run, tag, core, hz, sec, policy=1, lock=1):
    launch, wait = run
    name = f"rt-{tag}-{core}-{hz}-{policy}-{lock}.csv"
    print(name, flush=True)
    p = launch(f"taskset -c {core} build/period {hz} {sec} {policy} {lock} 256", name)
    wait(p, sec + 4)


def rt():
    with monitor("cores") as (launch, wait):
        for i in range(8):
            wait(launch(f"taskset -c {i} build/bench"), 10)
        # 按频率组间冷却，保留八核竞争并限制持续热功率
    loads(["idle", "perf", "io", "capped", "reserve"])


def loads(tags):
    for tag in tags:
        if tag not in ("idle", "idle2", "perf", "capped", "reserve", "io", "io2"):
            raise ValueError(tag)
        while max(int(read(z / "temp")) for z in zones) > 57000:
            time.sleep(2)
        with (
            settings(tag in ("perf", "reserve"), cap=tag in ("reserve", "capped")),
            monitor(tag) as run,
        ):
            launch, _wait = run
            if tag in ("capped", "reserve"):
                load = [
                    launch(f"taskset -c {i} build/bench load")
                    for i in range(8 if tag == "capped" else 7)
                ]
            if tag in ("io", "io2"):
                load = [launch("build/store read")]
            if tag == "idle":
                for core, policy, lock in [
                    ("0-7", 0, 0),
                    (7, 0, 1),
                    (7, 1, 0),
                    (7, 2, 1),
                    (4, 1, 1),
                ]:
                    period(run, tag, core, 1000, 6, policy, lock)
            for hz in [50, 100, 200, 500, 1000, 2000, 5000]:
                period(run, tag, 7, hz, 6 if hz != 1000 else 15)
                if tag in ("capped", "reserve", "io", "io2"):
                    assert all(p.poll() is None for p in load)


if __name__ == "__main__":
    if sys.argv[1] == "rt":
        rt()
    elif sys.argv[1] == "loads":
        loads(sys.argv[2:])
    else:
        with monitor(sys.argv[1]) as (launch, wait):
            before = irq_counts()
            wait(launch(" ".join(sys.argv[3:])), int(sys.argv[2]))
            print(changes(before))
