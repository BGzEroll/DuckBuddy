"""Read-only joint alignment. Serve r16 reference poses and save manual measurements locally."""

import argparse
import json
import subprocess
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "build/bring/src/tools/joint_align"))
import server as align

# Directions at q=0 from joint_align MJCF xaxis. Trunk axes forward, left, up.
moves = [
    "脚尖随整腿转向鸭子右侧",
    "整腿向鸭子左侧外展",
    "大腿向后摆",
    "固定大腿，小腿向前摆",
    "压低脚尖",
    "脖子整体后仰",
    "固定脖子，低头",
    "向鸭子左侧转头",
    "头顶向鸭子左侧歪",
    "轻轻张嘴",
    "脚尖随整腿转向鸭子右侧",
    "整腿向鸭子左侧内收",
    "大腿向前摆",
    "固定大腿，小腿向后摆",
    "抬高脚尖",
]
poses = [
    "保持机身水平直立",
    "机身前倾",
    "机身后倾",
    "向鸭子左侧倾",
    "向鸭子右侧倾",
    "水平向左转身",
]
folder = root / "build/walk"
folder.mkdir(parents=True, exist_ok=True)


def references():
    renderer = align.Renderer()
    for i, name in enumerate(align.JOINT_NAMES):
        if i == 9:
            continue
        view = "iso" if i in (0, 7, 10) else "front" if i in (1, 8, 11) else "side"
        for deg in (0, 18):
            data = renderer.render([0.0] * 15, [0, 0, -1], view, name, deg)
            if not data:
                raise RuntimeError(name)
            (folder / f"{i}-{deg}.jpg").write_bytes(data)


def measure(j, samples):
    zero, positive = samples[:2]
    delta = [b - a for a, b in zip(zero, positive)]
    order = sorted(range(15), key=lambda k: abs(delta[k]), reverse=True)
    k = order[0]
    if abs(delta[k]) < 45 or abs(delta[k]) < 2 * abs(delta[order[1]]):
        raise ValueError("变化太小或多个关节一起动，请扶住相邻关节再试")
    sign = 1 if delta[k] > 0 else -1
    low = samples[-1][k] if j != 9 else zero[k]
    if j != 9 and (low - zero[k]) * sign > -30:
        raise ValueError("反向位移不够，请越过零位再记录")
    span = sorted([low, positive[k]])
    return dict(
        id=k + 10,
        sign=sign,
        offset=zero[k] - 2048,
        span=span,
        wrap=span[0] < 0 or span[1] > 4095 or span[1] - span[0] > 2048,
    )


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, data, mime="application/json"):
        if mime == "application/json":
            data = json.dumps(data).encode()
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            return self.reply(
                Path(__file__).with_name("calibrate.html").read_bytes(), "text/html"
            )
        if self.path == "/list":
            return self.reply(
                dict(
                    names=[align.JOINT_CN[n] for n in align.JOINT_NAMES] + poses,
                    moves=moves,
                    done=records,
                )
            )
        if self.path in images:
            return self.reply((folder / self.path[1:]).read_bytes(), "image/jpeg")
        self.send_error(404)

    def do_POST(self):
        with capture_lock:
            self.mark()

    def mark(self):
        if (
            self.path != "/mark"
            or self.headers.get("Content-Type") != "application/json"
        ):
            return self.send_error(400)
        j, step = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        try:
            if j < 15:
                window = sample("j", 6)
                pos = [round(sum(v) / len(v)) for v in zip(*(s["pos"] for s in window))]
                if any(abs(x - y) > 5 for s in window for x, y in zip(s["pos"], pos)):
                    raise ValueError("请保持静止再记录")
                if step == 0:
                    pending[j] = [pos]
                    return self.reply(dict(zero=pos))
                points = pending[j][:step] + [pos]
                if j != 9 and step == 1:
                    measure(9, points)
                    pending[j] = points
                    return self.reply(dict(positive=pos))
                result = measure(j, points)
                if any(
                    r.get("id") == result["id"] and int(i) != j
                    for i, r in records.items()
                ):
                    raise ValueError(f"ID {result['id']} 已记录，请检查关节")
                result["points"] = points
            else:
                frames = sample("i", 250)
                (folder / f"imu-{j}.json").write_text(json.dumps(frames))
                result = dict(samples=len(frames))
            records[str(j)] = result
            output.write_text(json.dumps(records, indent=2))
            self.reply(result)
        except ValueError as exc:
            self.reply(dict(error=str(exc)))


def sample(cmd="s", n=1):
    reader.stdin.write(cmd + "\n")
    reader.stdin.flush()
    return [json.loads(reader.stdout.readline()) for _ in range(n)]


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("--render", action="store_true")
    cli.add_argument("--listen", default="127.0.0.1")
    cli.add_argument("--port", type=int, default=8782)
    cli.add_argument("reader", nargs=argparse.REMAINDER)
    args = cli.parse_args()
    if args.render:
        references()
        sys.exit()
    output = folder / "manual.json"
    records = json.loads(output.read_text()) if output.exists() else {}
    images = {"/" + f.name for f in folder.glob("*-*.jpg")}
    capture_lock = Lock()
    pending = {}
    with ThreadingHTTPServer((args.listen, args.port), Handler) as http:
        with subprocess.Popen(
            args.reader,
            text=True,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            start_new_session=True,
        ) as reader:
            try:
                print(sample(), flush=True)
                http.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                reader.stdin.close()
                print("capture exit", reader.wait(), flush=True)
