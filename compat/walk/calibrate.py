"""Read-only joint alignment. Serve r16 reference poses and save manual measurements locally."""

import argparse
import json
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


def joint_position(sid):
    samples = sample(f"p{sid}", 6)
    value = round(sum(samples) / len(samples))
    if any(abs(x - value) > 5 for x in samples):
        raise ValueError(f"请让 ID {sid} 暂停一下再点记录，其他关节可以动")
    return value


def measure(sid, start, end, jig):
    delta = end - start
    if abs(delta) > 2048:
        raise ValueError(f"ID {sid} 跨过单圈边界，请停止并检查")
    if abs(delta) < 20:
        raise ValueError(
            f"ID {sid} 只变化了 {abs(delta)} 个计数，请再移动一点或核对 ID"
        )
    return {
        "id": sid,
        "sign": 1 if delta > 0 else -1,
        "offset": jig[sid - 10] - 2048,
        "delta": delta,
        "wrap": min(start, end) < 0 or max(start, end) > 4095,
    }


def stationary():
    window = sample("j", 6)
    pos = [round(sum(v) / len(v)) for v in zip(*(s["pos"] for s in window))]
    if any(abs(x - y) > 5 for s in window for x, y in zip(s["pos"], pos)):
        raise ValueError("请保持静止再记录")
    return pos


def record_zero():
    pos = stationary()
    if not all(0 <= p <= 4095 for p in pos):
        raise ValueError("架上存在超出单圈的位置，请先检查")
    jig = {
        "ids": list(range(10, 25)),
        "pos": pos,
        "time": datetime.now().isoformat(timespec="seconds"),
    }
    jig_path.write_text(json.dumps(jig, indent=2))
    pending.clear()
    return jig


def record(j, step):
    if not jig_path.exists():
        raise ValueError("请先在架上记录全身零位")
    key = str(j)
    if j >= 15:
        frames = sample("i", 250)
        (folder / f"imu-{j}.json").write_text(json.dumps(frames))
        result = {"samples": len(frames)}
    elif step == "start":
        pending[j] = joint_position(ids[j])
        return {"ready": True}
    elif step == "direction":
        if j not in pending:
            raise ValueError("请先点记录起点")
        result = measure(
            ids[j],
            pending[j],
            joint_position(ids[j]),
            json.loads(jig_path.read_text())["pos"],
        )
        del pending[j]
    elif step in ("positive", "negative") and key in records:
        result = records[key].copy()
        value = joint_position(ids[j])
        delta = (value - 2048 - result["offset"]) * result["sign"]
        if not 0 <= value <= 4095 or abs(delta) > 2048:
            raise ValueError("超出单圈，请停止并检查，不要继续掰")
        if (step == "positive" and delta <= 0) or (step == "negative" and delta >= 0):
            raise ValueError("方向与记录不符，请检查是否已越过机械零位")
        if step == "positive":
            result.pop("negative", None)
            result.pop("span", None)
        result[step] = value
        if j == 9:
            result["negative"] = result["offset"] + 2048
        if "positive" in result and "negative" in result:
            result["span"] = sorted([result["positive"], result["negative"]])
    else:
        raise ValueError("请先完成方向识别")
    records[key] = result
    output.write_text(json.dumps(records, indent=2))
    return result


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
        if self.path == "/ids.png":
            return self.reply(
                (root / "model/cad/previews/DuckBuddy-servo-ids.png").read_bytes(),
                "image/png",
            )
        if self.path == "/list":
            return self.reply(
                {
                    "names": [align.JOINT_CN[n] for n in align.JOINT_NAMES] + poses,
                    "ids": ids,
                    "moves": moves,
                    "done": records,
                    "jig": json.loads(jig_path.read_text())
                    if jig_path.exists()
                    else None,
                }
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
            if step == "jig":
                if records:
                    raise ValueError("已有测量，不能覆盖全身零位")
                return self.reply(record_zero())
            if not isinstance(j, int) or not 0 <= j < 21:
                raise ValueError("请选择关节或姿态")
            self.reply(record(j, step))
        except ValueError as exc:
            self.reply({"error": str(exc)})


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
    jig_path = folder / "jig.json"
    output = folder / "manual.json"
    records = json.loads(output.read_text()) if output.exists() else {}
    # Older versions guessed IDs from the largest movement of any joint.
    records = {
        k: r for k, r in records.items() if int(k) >= 15 or r["id"] == ids[int(k)]
    }
    images = {"/" + f.name for f in folder.glob("*-*.jpg")}
    capture_lock = Lock()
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
            print(sample(), flush=True)
            http.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            reader.stdin.close()
            print("capture exit", reader.wait(), flush=True)
