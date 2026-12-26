#!/usr/bin/env python3
"""LAN keyboard remote. Only the existing robotd owns the bus and torque."""

import argparse
import asyncio
import json
import math
import secrets
import signal
import time
from pathlib import Path

from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

import walk

# r16 body frame: +x forward, +y left. Translation only.
SPEED = 0.16
VELOCITY = {
    "forward": (SPEED, 0.0),
    "reverse": (-SPEED, 0.0),
    "left": (0.0, SPEED),
    "right": (0.0, -SPEED),
}
SPEEDS = {name: vx or vy for name, (vx, vy) in VELOCITY.items()}
PAGE = Path(__file__).with_name("remote.html")
LEASE = 0.24


class Remote:
    def __init__(self, token):
        self.token = token
        self.owner = None
        self.direction = None
        self.expires = 0
        self.state = {"ready": False}
        self.updated = 0
        self.peers = set()

    async def stop(self):
        owner = self.owner
        self.owner = self.direction = None
        try:
            await asyncio.to_thread(walk.stop)
        except (OSError, ValueError, RuntimeError):
            self.state = {"ready": False}
        finally:
            if owner is not None:
                self.lease.close()

    async def command(self, ws, message):
        if message == "stop":
            await self.stop()
            return
        action, direction, stamp = message.split()
        now = time.monotonic()
        if (
            direction not in VELOCITY
            or not self.state["ready"]
            or not 0 <= now - float(stamp) < LEASE
            or now - self.updated >= LEASE
        ):
            if self.owner is ws:
                await self.stop()
            return
        if action == "press" and self.owner is None:
            try:
                self.lease = walk.claim()
            except RuntimeError:
                return
            self.owner = ws
            self.direction = direction
            self.mark = walk.stamp()
        elif not (
            action == "hold" and self.owner is ws and self.direction == direction
        ):
            return
        self.expires = now + LEASE
        try:
            ok = await asyncio.to_thread(
                walk.twist, self.mark, *VELOCITY[direction], 0.0
            )
        except (OSError, ValueError, RuntimeError):
            ok = False
        if not ok and self.owner is ws:
            await self.stop()

    async def session(self, ws):
        try:
            if await asyncio.wait_for(ws.recv(), 3) != self.token:
                await ws.close(1008, "invalid key")
                return
            self.peers.add(ws)
            async for message in ws:
                await self.command(ws, message)
        except (ConnectionClosed, TimeoutError, TypeError, ValueError):
            pass
        finally:
            self.peers.discard(ws)
            if self.owner is ws:
                await self.stop()

    async def telemetry(self):
        while True:
            if not self.peers:
                await asyncio.sleep(0.1)
                continue
            writer = None
            try:
                reader, writer = await asyncio.open_unix_connection(walk.sock)
                writer.write(
                    b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{"hz":10}}\n'
                )
                await writer.drain()
                await asyncio.wait_for(reader.readline(), 0.5)
                while self.peers:
                    line = await asyncio.wait_for(reader.readline(), LEASE)
                    frame = json.loads(line)["params"]
                    state = await asyncio.to_thread(walk.rpc, "gateway.status")
                    h = await asyncio.to_thread(walk.rpc, "robot.health")
                    g = frame["safety"]["gravity"]
                    ready = (
                        state["powered"]
                        and state["motion_allowed"]
                        and state["feedback_age_ms"] < 100
                        and h["healthy"]
                        and frame["policy"] in ("stand", "walk", "settle")
                        and not frame["safety"]["fallen"]
                    )
                    if self.owner and (not ready or self.mark != walk.stamp()):
                        await self.stop()
                    self.updated = time.monotonic()
                    self.state = {
                        "ready": ready,
                        "policy": frame["policy"],
                        "battery": h.get("battery") or {},
                        "hz": frame["loop"]["hz"],
                        "pitch": math.degrees(math.atan2(g[0], -g[2])),
                        "roll": math.degrees(math.atan2(-g[1], -g[2])),
                        "temp": h["motors"]["max_c"],
                        "speeds": SPEEDS,
                        "vy": frame["move"]["applied"][1],
                        "vx": frame["move"]["applied"][0],
                        "powered": state["powered"],
                    }
            except (OSError, ValueError, RuntimeError, KeyError, TypeError):
                if self.owner:
                    await self.stop()
                self.state = {"ready": False}
                await asyncio.sleep(0.4)
            finally:
                if writer:
                    writer.close()

    async def watch(self):
        while True:
            now = time.monotonic()
            if self.owner and (now >= self.expires or now - self.updated >= LEASE):
                await self.stop()
            for ws in tuple(self.peers):
                try:
                    await asyncio.wait_for(
                        ws.send(
                            json.dumps(
                                dict(
                                    self.state,
                                    stamp=now,
                                    busy=self.owner not in (None, ws),
                                    direction=self.direction,
                                )
                            )
                        ),
                        0.05,
                    )
                except (ConnectionClosed, TimeoutError):
                    if self.owner is ws:
                        await self.stop()
                    ws.transport.close()
            await asyncio.sleep(0.05)


async def main(host, port, token_file=None):
    token = token_file.read_text().strip() if token_file else secrets.token_urlsafe(18)
    if not token:
        raise ValueError("Empty remote key")
    app = Remote(token)
    base = f"http://{host}:{port}"
    page = PAGE.read_text()

    def http(conn, request):
        if request.path == "/control" and request.headers.get("Origin") == base:
            return None
        if request.path != "/":
            return conn.respond(404, "Not found")
        res = conn.respond(200, page)
        del res.headers["Content-Type"]
        res.headers["Content-Type"] = "text/html; charset=utf-8"
        res.headers["Cache-Control"] = "no-store"
        res.headers["X-Frame-Options"] = "DENY"
        res.headers["Referrer-Policy"] = "no-referrer"
        return res

    done = asyncio.Event()
    asyncio.get_running_loop().add_signal_handler(signal.SIGTERM, done.set)
    async with serve(
        app.session,
        host,
        port,
        process_request=http,
        origins=[base],
        compression=None,
        max_size=128,
        ping_interval=5,
        ping_timeout=3,
    ):
        print(f"{base}/#{token}", flush=True)
        tasks = [asyncio.create_task(app.telemetry()), asyncio.create_task(app.watch())]
        try:
            await done.wait()
        finally:
            if app.owner:
                await app.stop()
            for task in tasks:
                task.cancel()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8784)
    parser.add_argument(
        "--token-file", type=Path, help="Reuse a private session key during a UI update"
    )
    args = parser.parse_args()
    asyncio.run(main(args.host, args.port, args.token_file))
