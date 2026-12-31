"""现场播放页。开发机生成提示音，通过单向事件推送给浏览器。"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import base64, io, json, math, struct, sys, time, wave

page = Path(__file__).with_name("index.html")
folder = Path(sys.argv[1])
folder.mkdir(parents=True, exist_ok=True)
state = folder / "event"


def audio(mode):
    # 一次轻提示、停试急响、结束双响。编码和声响均由后端决定。
    n, hz, span = {
        "start": (1, 790, 0.55),
        "stop": (5, 480, 0.10),
        "done": (2, 780, 0.14),
        "off": (2, 780, 0.14),
        "preview": (1, 780, 0.16),
    }.get(mode, (0, 0, 0))
    if not n:
        return ""
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wav:
        wav.setparams((1, 2, 16000, 0, "NONE", ""))
        for i in range(n):
            if i:
                wav.writeframes(bytes(2800))
            samples = int(16000 * span)
            wav.writeframes(
                b"".join(
                    struct.pack(
                        "<h",
                        int(
                            14000 * math.sin(math.tau * hz * j / 16000) * min(1, j / 140, (samples - j) / 140)
                        ),
                    )
                    for j in range(samples)
                )
            )
    return "data:audio/wav;base64," + base64.b64encode(buf.getvalue()).decode()


if sys.argv[2] != "serve":
    temp = folder / "next"
    temp.write_text(json.dumps(dict(id=str(time.time_ns()), mode=sys.argv[2], text=sys.argv[3])))
    temp.replace(state)
    sys.exit()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        key = self.path.split("?", 1)[0]
        if key == "/":
            body = page.read_bytes()
            kind = "text/html; charset=utf-8"
        elif key == "/preview":
            body = audio("preview").encode()
            kind = "text/plain"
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
                    event = json.loads(value)
                    if last is not None:
                        event["audio"] = audio(event["mode"])
                    self.wfile.write(b"data: " + json.dumps(event).encode() + b"\n\n")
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


class Server(ThreadingHTTPServer):
    def handle_error(self, request, address):
        if not isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError)):
            super().handle_error(request, address)


Server((sys.argv[3], int(sys.argv[4])), Handler).serve_forever()
