#!/usr/bin/env python3
"""通过本机 OpenOCD RTT 提供只读的局域网监视页。"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import socket
import threading
import time

from monitor import records, physical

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
    while True:
        try:
            with socket.create_connection(("127.0.0.1", 9090), timeout=4) as sock:
                for kind, fine, data in records(sock):
                    if kind == 3:
                        latest["status"] = [time.monotonic(), fine, *data]
                    else:
                        latest[str(kind)] = [time.monotonic(), data[0], *physical(kind, data[1:])]
        except OSError:
            pass
        time.sleep(1)


if __name__ == "__main__":
    threading.Thread(target=receive, daemon=True).start()
    ThreadingHTTPServer(("0.0.0.0", 18087), Handler).serve_forever()
