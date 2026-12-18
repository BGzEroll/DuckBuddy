#!/usr/bin/env python3
"""通过本机 RTT 提供只读的局域网监视页。"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time

from monitor import live_records, physical, AXES, FUSION, CLOCK, STATUS, SERVO, tick_us

page = Path(__file__).with_name("index.html").read_bytes()
viewer = Path(__file__).with_name("attitude.js").read_bytes()
latest = {}


class Handler(BaseHTTPRequestHandler):
    disable_nagle_algorithm = True

    def log_message(self, *args):
        pass

    def stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            while True:
                # 每个客户端只推送当下快照，不给 RTT 接收线程增加逐帧排队。
                data = json.dumps(dict(latest, now=time.monotonic()), separators=(",", ":"))
                self.wfile.write(f"data: {data}\n\n".encode())
                time.sleep(1/60)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        if self.path == "/stream":
            return self.stream()
        if self.path == "/data":
            body = json.dumps(dict(latest, now=time.monotonic())).encode()
            mime = "application/json"
        elif self.path == "/attitude.js":
            body, mime = viewer, "text/javascript"
        elif self.path == "/":
            body, mime = page, "text/html"
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


def receive():
    sync = None
    group = []
    ages = {AXES: [], FUSION: []}
    for frame in live_records():
        if frame is None:
            latest.clear()
            group = []
            sync = None
            ages = {AXES: [], FUSION: []}
            continue
        kind, fine, data = frame
        if kind == STATUS:
            latest["status"] = dict(data._asdict(), time=time.monotonic(), fine=fine,
                                    ages=[sum(v)/len(v) if v else None for v in ages.values()])
            ages = {AXES: [], FUSION: []}
        elif kind == SERVO:
            if data.index == 0:
                group = []
            if data.index == len(group) and (not group or group[0]["ok"] == data.ok):
                group.append(dict(data._asdict(), time=time.monotonic()))
                if len(group) == data.count:
                    latest.update(servo=group[0], servos=group)
        elif kind == CLOCK:
            sync = data
        else:
            ticks, pub, *raw = data
            latest[str(kind)] = [time.monotonic(), ticks, pub, *physical(kind, raw)]
            if sync:
                dt = ((ticks-sync[0]+2**31) % 2**32) - 2**31
                dc = ((pub-sync[1]+2**31) % 2**32) - 2**31
                if abs(dt) < 4608:
                    ages[kind].append(dc/64-dt*tick_us(fine))


if __name__ == "__main__":
    threading.Thread(target=receive, daemon=True).start()
    ThreadingHTTPServer(("0.0.0.0", 18087), Handler).serve_forever()
