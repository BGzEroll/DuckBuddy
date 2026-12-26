"""Read-only joint alignment. The jig, direction and each endpoint are independent."""

import argparse
import json
import math
import subprocess
import sys
import tomllib
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "build/bring/src/tools/joint_align"))
import server as align

mapping = tomllib.loads((root / "compat/policy/mapping.toml").read_text())
id_by_joint = dict(zip(mapping["joint"], mapping["id"], strict=True))
ids = [id_by_joint[name] for name in align.JOINT_NAMES]
# Directions at q=0 from joint_align MJCF xaxis. Trunk axes forward, left, up.
moves = [
    ["左腿连同脚尖转向鸭子右侧", "左腿连同脚尖转向鸭子左侧"],
    ["左腿向外展开", "左腿向内收"],
    ["左大腿向后摆", "左大腿向前摆"],
    ["左小腿相对大腿向前摆", "左小腿相对大腿向后摆"],
    ["压低左脚尖", "抬高左脚尖"],
    ["脖子整体后仰", "脖子整体前倾"],
    ["头相对脖子低头", "头相对脖子抬起"],
    ["向鸭子左侧转头", "向鸭子右侧转头"],
    ["头顶向鸭子左侧歪", "头顶向鸭子右侧歪"],
    ["轻轻张嘴", "合上嘴"],
    ["右腿连同脚尖转向鸭子右侧", "右腿连同脚尖转向鸭子左侧"],
    ["右腿向内收", "右腿向外展开"],
    ["右大腿向前摆", "右大腿向后摆"],
    ["右小腿相对大腿向后摆", "右小腿相对大腿向前摆"],
    ["抬高右脚尖", "压低右脚尖"],
]
folder = root / "build/walk"
motions = folder / "motions"
capture_lock = Lock()


def sample(command, count):
    reader.stdin.write(command + "\n")
    reader.stdin.flush()
    rows = []
    for _ in range(count):
        line = reader.stdout.readline()
        if not line:
            raise ConnectionError
        rows.append([int(x) for x in line.split()])
    return rows


def stable(values):
    value = round(sum(values) / len(values))
    if any(abs(x - value) > 5 for x in values):
        raise ValueError("请让待测关节停一下再记录。")
    if not 0 <= value <= 4095:
        raise ValueError("超出单圈范围，请停止并检查。")
    return value


def position(sid):
    return stable([row[0] for row in sample(f"p{sid}", 6)])


def record_zero():
    if jig_path.exists():
        raise ValueError("已有全身零位，无需重复记录。")
    pos = [stable(v) for v in zip(*sample("j", 6), strict=True)]
    jig = {
        "ids": list(range(10, 25)),
        "pos": pos,
        "time": datetime.now().isoformat(timespec="seconds"),
    }
    jig_path.write_text(json.dumps(jig, indent=2))
    return jig


def measure(j, start, end, zero, previous):
    delta = end - start
    if abs(delta) > 2048:
        raise ValueError("读数跨过单圈边界，请停止并检查。")
    if abs(delta) < 20:
        raise ValueError(f"ID {ids[j]} 仅变化 {abs(delta)} 个计数，请再移动一点。")
    sign = 1 if delta > 0 else -1
    # A repeated direction check leaves the independently measured ends intact.
    result = previous.copy() if previous.get("sign") == sign else {}
    result.update(id=ids[j], sign=sign, offset=zero - 2048, delta=delta)
    return result


def endpoint(j, step, value, previous):
    result = previous.copy()
    zero = 2048 + result["offset"]
    delta = (value - zero) * result["sign"]
    if abs(delta) > 2048:
        raise ValueError("超出单圈范围，请停止并检查。")
    if (step == "positive" and delta <= 0) or (step == "negative" and delta >= 0):
        raise ValueError("当前读数不在所选一侧。请核对方向，遇阻不要继续推。")
    result[step] = value
    if j == 9:
        result["negative"] = zero
    if "positive" in result and "negative" in result:
        result["span"] = sorted([result["positive"], result["negative"]])
        lo, hi = [
            (result[k] - zero) * result["sign"] * math.tau / 4096
            for k in ("negative", "positive")
        ]
        result["limit_rad"] = [lo, hi]
        result["home_ok"] = lo <= align.HOME[j] <= hi
    return result


def record(j, step):
    if not jig_path.exists():
        raise ValueError("请先记录全身零位。")
    key = str(j)
    sid = ids[j]
    previous = records.get(key, {})
    if step == "start":
        pending[key] = position(sid)
        return {"start": pending[key]}
    if step == "direction":
        if key not in pending:
            raise ValueError("请先点记录起点。")
        zero = json.loads(jig_path.read_text())["pos"][sid - 10]
        result = measure(j, pending[key], position(sid), zero, previous)
        del pending[key]
    elif (
        step in ("positive", "negative")
        and previous
        and not (j == 9 and step == "negative")
    ):
        result = endpoint(j, step, position(sid), previous)
    else:
        raise ValueError("请先确认所选关节的方向。")
    records[key] = result
    tmp = output.with_suffix(".tmp")
    tmp.write_text(json.dumps(records, indent=2))
    tmp.replace(output)
    return result


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, data, mime="application/json"):
        if mime == "application/json":
            data = json.dumps(data).encode()
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header(
            "Cache-Control",
            "private, max-age=3600" if mime.startswith("image/") else "no-store",
        )
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            return self.reply(
                Path(__file__).with_name("calibrate.html").read_bytes(), "text/html"
            )
        if self.path == "/ids.png":
            return self.reply(
                (root / "model/cad/previews/DuckBuddy-servo-ids.png").read_bytes(),
                "image/png",
            )
        if self.path == "/list":
            return self.reply(
                {
                    "names": [align.JOINT_CN[n] for n in align.JOINT_NAMES],
                    "home": [math.degrees(v) for v in align.HOME],
                    "ids": ids,
                    "moves": moves,
                    "done": records,
                    "pending": pending,
                    "jig": json.loads(jig_path.read_text())
                    if jig_path.exists()
                    else None,
                }
            )
        if self.path in images:
            return self.reply(images[self.path].read_bytes(), "image/webp")
        self.send_error(404)

    def do_POST(self):
        if (
            self.path != "/mark"
            or self.headers.get("Content-Type") != "application/json"
        ):
            return self.send_error(400)
        j, step = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        if not isinstance(j, int) or not 0 <= j < len(ids):
            return self.send_error(400)
        try:
            with capture_lock:
                if step == "jig":
                    result = record_zero()
                elif step == "live":
                    result = {"value": sample(f"l{ids[j]}", 1)[0][0]}
                else:
                    result = record(j, step)
        except ValueError as exc:
            result = {"error": str(exc)}
        except (BrokenPipeError, ConnectionError):
            result = {"error": "采集连接断开，已保存的数据仍保留。请暂停操作。"}
        self.reply(result)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("--render", action="store_true")
    cli.add_argument("--listen", default="127.0.0.1")
    cli.add_argument("--port", type=int, default=8782)
    cli.add_argument("--data", type=Path, default=folder)
    cli.add_argument("reader", nargs=argparse.REMAINDER)
    args = cli.parse_args()
    if args.render:
        from motion_images import references

        motions.mkdir(parents=True, exist_ok=True)
        references(motions)
        sys.exit()
    jig_path = args.data / "jig.json"
    output = args.data / "manual.json"
    records = json.loads(output.read_text()) if output.exists() else {}
    records = {
        k: r for k, r in records.items() if 0 <= int(k) < 15 and r["id"] == ids[int(k)]
    }
    images = {"/" + f.name: f for f in motions.glob("*.webp")}
    pending = {}
    with (
        ThreadingHTTPServer((args.listen, args.port), Handler) as http,
        subprocess.Popen(
            args.reader,
            text=True,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            start_new_session=True,
        ) as reader,
    ):
        try:
            if reader.stdout.readline().strip() != "ready":
                sys.exit("servo inventory failed")
            http.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            reader.stdin.close()
            print("capture exit", reader.wait(), flush=True)
