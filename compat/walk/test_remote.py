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
        self.calls = []
        self.enterContext(patch.object(remote.walk, "stop_file", self.stop_file))
        self.enterContext(patch.object(remote.walk, "rpc", self.rpc))
        self.app = remote.Remote("test")
        self.app.state = {"ready": True}
        self.app.updated = time.monotonic()
        self.client = object()

    def rpc(self, method, **params):
        self.calls.append((method, params.get("vx")))

    def send(self, action, direction="forward", client=None):
        self.app.command(client or self.client, f"{action} {direction} {time.monotonic()}")

    def test_release_and_owner(self):
        self.send("press")
        self.send("press", "reverse", object())
        self.app.command(self.client, "stop")
        self.send("hold")
        self.send("press", "reverse")
        self.stop_file.touch()
        self.send("hold", "reverse")
        self.assertEqual(self.calls, [
            ("robot.move", 0.16), ("robot.stop", None),
            ("robot.move", -0.22), ("robot.stop", None),
        ])

    def test_stale_and_unpowered(self):
        self.app.command(self.client, "press forward 0")
        self.app.state = {"ready": False}
        self.send("press")
        self.assertFalse(self.calls)

    async def test_lost_heartbeat(self):
        self.send("press")
        watchdog = asyncio.create_task(self.app.watch())
        try:
            await asyncio.sleep(remote.LEASE + 0.12)
            self.assertEqual(self.calls[-1], ("robot.stop", None))
            self.app.updated = time.monotonic()
            self.send("hold")
            self.assertIsNone(self.app.owner)
        finally:
            watchdog.cancel()
            await asyncio.gather(watchdog, return_exceptions=True)


if __name__ == "__main__":
    unittest.main()
