"""Read-only overlay for the original installed r16 web console."""

import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path.home() / "duckweb"))
os.environ["DUCK_CONSOLE_ROBOT_CONFIG"] = str(
    Path.home() / "r16-ro/current/robotd.toml"
)
import duckconsole as base
from status import rpc


class Console(base.ConsoleHandler):
    def do_POST(self):
        self._json({"ok": False, "reason": "Gateway 装机只读，操作锁定"}, 403)

    def _json(self, obj, code=200):
        if self.path.split("?")[0] == "/api/console":
            try:
                info = rpc("gateway.status")
                mode = info["backend"]
            except (OSError, RuntimeError, ValueError):
                mode = "offline"
            msg = {
                "recording-replay": "历史记录回放 · 非当前实机",
                "gateway-read-only": "实机只读 · 未标定",
                "offline": "未连接",
            }.get(mode, "未知")
            obj.update(
                ready=False,
                controls=False,
                actions={},
                action_catalog=[],
                backend=mode,
                reason=msg + " · 运动锁定",
            )
        return super()._json(obj, code)

    def _send(self, code, body, ctype):
        if self.path.split("?")[0] in ("/", "/index.html") and code == 200:
            body = body.replace(
                b"<body>",
                b"<body>"
                + """<div style="background:#633500;color:white;padding:10px;text-align:center" id="lock">装机只读 · 所有运动入口锁定</div>
            <script>async function lockStatus(){let r=await(await fetch('/api/console')).json();document.getElementById('lock').textContent=r.reason}lockStatus();setInterval(lockStatus,5000)</script>""".encode(),
            )
        return super()._send(code, body, ctype)


if __name__ == "__main__":
    base.duckweb.Handler = Console
    base.duckweb.main()
