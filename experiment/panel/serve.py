"""开发机的只读提示页。网页只能报告音频状态，运动入口不在 HTTP 服务中。"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import time, json, sys, subprocess
from urllib.parse import urlsplit, parse_qs

page = Path(__file__).with_name("index.html")
folder = Path(sys.argv[1])
folder.mkdir(parents=True, exist_ok=True)
state = folder / "event"
ack = folder / "ack"


def publish(mode, text):
    tag = str(time.time_ns())
    temp = folder / "next"
    temp.write_text(json.dumps(dict(id=tag, mode=mode, text=text)))
    temp.replace(state)
    return tag


def relay(command):
    # SSH 和候选已经完成启动才允许提示。网页没有控制命令，只有音频调度回执。
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as task:
        for line in task.stdout:
            if line.strip() != "CUE":
                print(line, end="", flush=True)
                continue
            tag = publish("start", "请在旁防跌，手离开关节。长响时开始。")
            for _ in range(100):
                if ack.exists():
                    fields = ack.read_text().split()
                    if len(fields) == 2 and fields[0] == tag:
                        break
                time.sleep(0.025)
            else:
                task.stdin.close()
                publish("idle", "未收到音频回执，本次动作未下发")
                return 1
            first = int(fields[1])
            deadline = first + 5_000_000_000
            time.sleep(max(0.0, (deadline - time.monotonic_ns()) * 1e-9))
            # 只唤醒已在 sendmsg 前等待的进程，不再建连、加载或编译。
            task.stdin.write("GO\n")
            task.stdin.flush()
            sent = time.monotonic_ns()
            publish("run", "任务执行中，请在旁防跌")
            print(f"提示音到下发信号 {(sent-first)/1e6:.2f} ms", flush=True)
        result = task.wait()
    if result:
        publish("stop", "本轮未完成，请查看当前支撑状态")
    elif sys.argv[3] == "cycle":
        publish("done", "任务完成，已坐稳，仍有支撑力")
    return result


if sys.argv[2] == "relay":
    sys.exit(relay(sys.argv[4:]))
if sys.argv[2] != "serve":
    print(publish(sys.argv[2], sys.argv[3]))
    sys.exit()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        key = urlsplit(self.path).path
        if key == "/":
            body = page.read_bytes()
            kind = "text/html; charset=utf-8"
        elif key == "/status":
            body = state.read_bytes() if state.exists() else b"{}"
            kind = "application/json"
        elif key == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = None
            while True:
                value = state.read_bytes() if state.exists() else b"{}"
                if last != value:
                    self.wfile.write(b"data: " + value + b"\n\n")
                    last = value
                else:
                    self.wfile.write(b":\n\n")
                self.wfile.flush()
                time.sleep(0.08)
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        u = urlsplit(self.path)
        if u.path != "/audio":
            return self.send_error(404)
        params = parse_qs(u.query)
        key = params.get("id", [""])[0]
        lead = params.get("lead", [""])[0]
        if key.isdecimal() and lead.isdecimal() and len(lead) <= 6:
            first = time.monotonic_ns() + int(lead) * 1000
            ack.write_text(f"{key} {first}")
        self.send_response(204)
        self.end_headers()


class Server(ThreadingHTTPServer):
    def handle_error(self, request, address):
        if not isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError)):
            super().handle_error(request, address)


Server((sys.argv[3], int(sys.argv[4])), Handler).serve_forever()
