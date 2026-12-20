"""检查已归档数据的内部一致性，不连接硬件。"""

import csv
import re
import tarfile
from collections import Counter
from pathlib import Path

root = Path("results")
with tarfile.open(root / "raw.tar.xz") as tar:
    files = {m.name: tar.extractfile(m).read().decode() for m in tar if m.isfile()}


def rows(table):
    return list(csv.DictReader((root / (table + ".csv")).read_text().splitlines()))


def count(text):
    return sum(bool(re.match(r"^\d+,", s)) for s in text.splitlines())


def irqs(s, dev):
    return int(re.search(r"'" + re.escape(dev) + r"': (\d+)", s)[1])


for prefix in ("", "first/"):
    for line in files[prefix + "inference-irq.txt"].splitlines():
        model = line.split()[0]
        if not model.startswith("vip-"):
            continue
        text = files[prefix + model + ".csv"]
        assert count(text) == irqs(line, "vipcore_0") > 0
        assert all(
            int(s.split(",")[4]) > 0 for s in text.splitlines() if re.match(r"^\d+,", s)
        )
for tag in ["mixbase", "mixirq", "mixlittle", "mixfull", "sustain", "policy"]:
    status = files[tag + "-status.txt"]
    calls = count(files[tag + "-yolo.txt"]) + count(files.get(tag + "-cnn.txt", ""))
    assert irqs(status, "vipcore_0") == calls
    assert "overrun" not in files[tag + ".log"]
    if tag in ("sustain", "policy"):
        assert all(s.endswith("True 0") for s in status.splitlines()[:-1])
        video = next(r for r in rows("video") if r["test"] == tag + "-video")
        assert (
            int(video["frames"])
            == int(video["expected"])
            == irqs(status, "cedar_dev_ve2")
        )
        cnn = [
            int(x.split(",")[2])
            for x in files[tag + "-cnn.txt"].splitlines()
            if re.match(r"^\d+,", x)
        ]
        assert (
            len(set(cnn)) == 2
            and cnn[::2] == [cnn[0]] * len(cnn[::2])
            and cnn[1::2] == [cnn[1]] * len(cnn[1::2])
        )
for line in files["queue-irq.txt"].splitlines():
    k = "queue-" + line.split()[0]
    assert count(files[k + "-stand.txt"]) + count(
        files.get(k + "-yolo.txt", "")
    ) == irqs(line, "vipcore_0")
for p, s in files.items():
    if p.startswith("rt-") and s:
        assert len(s.splitlines()) - 2 == next(
            int(x["n"])
            for x in rows("rt")
            if f"rt-{x['tag']}-{x['core']}-{x['hz']}-{x['policy']}-{x['lock']}.csv" == p
        )
    if p.startswith("ipc-") and p.endswith(".csv"):
        assert count(s) == 5000 and "bells=5000 fault=0" in s
        assert Counter(x.split(",")[0] for x in s.splitlines()[3:]) == {
            str(k): 1000 for k in (0, 64, 256, 1024, 3072)
        }
print(
    len(files),
    "files,",
    len(rows("rt")),
    "period runs,",
    sum(int(x["n"]) for x in rows("rt")),
    "samples: OK",
)
