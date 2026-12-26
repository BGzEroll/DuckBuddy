"""Exercise the remote on an isolated mock socket, never on the running robot."""

import asyncio
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import remote


class RemoteTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.stop_file = Path(temp.name) / "stop"
        self.stop_file.touch()
        self.enterContext(patch.object(remote.walk, "root", Path(temp.name)))
        self.calls = []
        self.enterContext(patch.object(remote.walk, "stop_file", self.stop_file))
        self.enterContext(patch.object(remote.walk, "rpc", self.rpc))
        self.app = remote.Remote("test")
        self.app.state = {"ready": True}
        self.app.updated = time.monotonic()
        self.client = object()

    def rpc(self, method, **params):
        self.calls.append((method, params))
        return {"accepted": True}

    async def send(self, action, direction="forward", client=None):
        await self.app.command(
            client or self.client, f"{action} {direction} {time.monotonic()}"
        )

    async def test_release_and_owner(self):
        await self.send("press")
        await self.send("press", "reverse", object())
        await self.app.command(self.client, "stop")
        await self.send("hold")
        await self.send("press", "reverse")
        self.stop_file.write_text("external stop")
        await self.send("hold", "reverse")
        self.assertEqual(
            self.calls,
            [
                ("robot.move", dict(vx=0.16, vy=0.0, vyaw=0.0)),
                ("robot.stop", {}),
                ("robot.move", dict(vx=-0.16, vy=0.0, vyaw=0.0)),
                ("robot.stop", {}),
            ],
        )

    async def test_strafe_without_yaw(self):
        for direction, vy in (("left", 0.16), ("right", -0.16)):
            await self.send("press", direction)
            await self.send("hold", direction)
            await self.app.command(self.client, "stop")
            move = ("robot.move", dict(vx=0.0, vy=vy, vyaw=0.0))
            self.assertEqual(self.calls[-3:], [move, move, ("robot.stop", {})])

    async def test_stale_and_unpowered(self):
        await self.app.command(self.client, "press forward 0")
        self.app.state = {"ready": False}
        await self.send("press")
        self.assertFalse(self.calls)

    async def test_stop_preempts_cli(self):
        with remote.walk.claim():
            mark = remote.walk.stamp()
            await self.send("press")
            self.assertIsNone(self.app.owner)
            await self.app.command(self.client, "stop")
            self.assertFalse(remote.walk.twist(mark, 0.16, 0.0, 0.0))
            self.assertEqual(self.calls, [("robot.stop", {})])

    async def test_lost_heartbeat(self):
        await self.send("press")
        watchdog = asyncio.create_task(self.app.watch())
        try:
            await asyncio.sleep(remote.LEASE + 0.12)
            self.assertEqual(self.calls[-1], ("robot.stop", {}))
            self.app.updated = time.monotonic()
            await self.send("hold")
            self.assertIsNone(self.app.owner)
        finally:
            watchdog.cancel()
            await asyncio.gather(watchdog, return_exceptions=True)


if __name__ == "__main__":
    unittest.main()
