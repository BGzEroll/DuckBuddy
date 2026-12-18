#!/usr/bin/env python3
"""通过本机 OpenOCD RTT 提供只读的局域网监视页。"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time

from monitor import live_records, physical, AXES, FUSION, CLOCK, STATUS, tick_us

page = Path(__file__).with_name("index.html").read_bytes()
latest = {}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path == "/data":
            body = json.dumps(dict(latest, now=time.monotonic())).encode()
            mime = "application/json"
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
    ages = {AXES: [], FUSION: []}
    for frame in live_records():
        if frame is None:
            latest.clear()
            sync = None
            ages = {AXES: [], FUSION: []}
            continue
        kind, fine, data = frame
        if kind == STATUS:
            latest["status"] = dict(data._asdict(), time=time.monotonic(), fine=fine,
                                    ages=[sum(v)/len(v) if v else None for v in ages.values()])
            ages = {AXES: [], FUSION: []}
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
