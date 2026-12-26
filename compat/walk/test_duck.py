"""Agent command tests use recorded state shapes only. No IPC or hardware."""

import unittest
from contextlib import nullcontext
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
from unittest.mock import patch

loader = SourceFileLoader("duck", str(Path(__file__).with_name("duck")))
duck = module_from_spec(spec_from_loader(loader.name, loader))
loader.exec_module(duck)


def pose(policy="stand", **fields):
    return dict(
        {
            "policy": policy,
            "rest": {},
            "enabled": True,
            "seated": policy == "sit",
            "gyro": [0.0, 0.0, 0.0],
            "joints": [0.0] * 5 + [0.21] + [0.0] * 9,
            "safety": {"gravity": [0.0, 0.0, -1.0], "fallen": False},
            "torque_ids": list(range(10, 24)),
            "phase": policy,
            "pitch": 0.0,
        },
        **fields,
    )


class Commands(unittest.TestCase):
    def setUp(self):
        self.command = self.enterContext(patch.object(duck, "command"))
        self.head = self.enterContext(patch.object(duck, "seat_head"))
        self.rpc = self.enterContext(patch.object(duck.walk, "rpc"))
        self.status = self.enterContext(patch.object(duck, "status"))
        self.stop = self.enterContext(patch.object(duck, "stop"))
        self.wait = self.enterContext(
            patch.object(duck, "wait", side_effect=self.confirm)
        )

    def confirm(self, test, label, **kwargs):
        f = pose("sit") if label == "坐姿回稳" else self.final
        self.assertTrue(test(f), label)
        return f

    def test_goals_are_idempotent(self):
        for name in ["sit", "stand"]:
            self.final = pose(name)
            self.status.return_value = self.stop.return_value = self.final
            self.assertEqual(getattr(duck, name)()["policy"], name)
        self.command.assert_not_called()
        self.rpc.assert_not_called()

    def test_stand_selects_exactly_one_path(self):
        self.status.return_value = pose("sit")
        self.final = pose()
        duck.stand()
        self.rpc.assert_called_once_with("gateway.staged")
        self.command.assert_not_called()
        duck.stand(False)
        self.command.assert_called_once_with("do", skill="sit_toggle")

    def test_deep_wake_reacquires_before_stepping(self):
        self.status.return_value = pose(
            "sit",
            phase="resting",
            torque_ids=[],
            rest={"reason": "asked", "deep": True},
        )
        self.wait.side_effect = [
            pose("held", enabled=False, torque_ids=[]),
            pose("sit"),
            pose(),
        ]
        with patch.object(duck, "brace", return_value=pose("sit")) as pickup:
            duck.stand()
        pickup.assert_called_once()
        self.command.assert_called_once_with("relax")
        self.rpc.assert_called_once_with("gateway.staged")

    def test_stand_while_walking_only_stops(self):
        self.status.return_value = pose("walk")
        self.final = pose()
        with patch.object(duck.walk, "stop") as stop:
            duck.stand()
            stop.assert_called_once()
        self.command.assert_not_called()
        self.rpc.assert_not_called()

    def test_hot_rest_does_not_rearm(self):
        self.status.return_value = pose("sit", phase="resting", rest={"reason": "hot"})
        with self.assertRaises(RuntimeError):
            duck.stand()
        self.command.assert_not_called()

    def test_sit_does_not_launch_getup_from_floor(self):
        self.stop.return_value = pose(
            "held",
            enabled=False,
            torque_ids=[],
            safety={"fallen": True, "gravity": [1.0, 0.0, 0.0]},
        )
        with self.assertRaises(RuntimeError):
            duck.sit()
        self.command.assert_not_called()

    def test_settled_and_motion_are_distinct(self):
        self.assertFalse(duck.standing(pose(gyro=[0.0, 2.0, 0.0])))
        self.assertFalse(duck.standing(pose("lie_rise")))
        self.assertFalse(duck.standing(pose(torque_ids=[])))
        self.assertTrue(duck.standing(pose()))

    def test_landing_depends_on_measured_progress(self):
        self.stop.return_value = pose()
        self.final = pose("sit", pitch=-4.0)
        folded = [0.0] * 15
        folded[3], folded[13] = 1.2, -1.2

        def advance(test, label, **_):
            if label == "下蹲":
                self.assertFalse(test(pose("sit")))
                self.assertTrue(test(pose("sit", pitch=-8.0)))
            elif label == "腿架着地":
                self.assertFalse(test(pose("sit", joints=folded, pitch=-19.0)))
                self.assertTrue(test(pose("sit", joints=folded, pitch=-6.0)))
            elif label == "坐稳":
                self.assertFalse(test(pose("sit", pitch=-18.0)))
                self.assertTrue(test(self.final))
            return self.final

        self.wait.side_effect = advance
        with (
            patch.object(duck.walk, "command_lock", return_value=nullcontext()),
            patch.object(duck.walk, "stamp", return_value=b""),
        ):
            duck.sit()
        self.command.assert_called_once_with("do", skill="sit_toggle")
        self.assertEqual(
            [c.kwargs for c in self.head.call_args_list],
            [{}, {"lowering": True}, {"landed": True}],
        )

    def test_abort_does_not_need_the_running_tasks_lease(self):
        self.final = pose("paused")
        with (
            patch.object(duck.walk, "claim", side_effect=AssertionError),
            patch.object(duck.walk, "stop"),
        ):
            result = duck.run(duck.argparse.Namespace(action="abort"))
        self.assertEqual(result["policy"], "paused")
        self.rpc.assert_called_once_with("gateway.abort")
        self.command.assert_not_called()

    def test_capture_defaults_to_ssh_stdout(self):
        with (
            patch.object(
                duck.sys, "argv", ["duck", "capture", "--ticks", "--time", "3"]
            ),
            patch.object(duck, "run", return_value=None) as run,
        ):
            self.assertEqual(duck.main(), 0)
        self.assertEqual(run.call_args.args[0].out, Path("-"))

    def test_ram_only(self):
        with (
            patch.object(duck.subprocess, "check_output", return_value="ext4\n"),
            self.assertRaises(RuntimeError),
        ):
            duck.walk.require_ram(Path.cwd())
        with patch.object(duck.subprocess, "check_output", return_value="tmpfs\n"):
            duck.walk.require_ram(Path.cwd())

    def test_deep_waits_for_a_measured_low_head(self):
        self.stop.return_value = pose("sit")
        self.final = pose("sit", phase="resting", rest={"deep": True}, torque_ids=[])

        def advance(test, label, **_):
            if label == "坐稳":
                return self.stop.return_value
            if label.startswith("带力低头"):
                self.command.assert_not_called()
                self.rpc.assert_called_once_with("gateway.park")
                pending = pose(
                    "sit", action={"phase": "park", "fraction": 1.0}, head_low=False
                )
                self.assertFalse(test(pending))
                pending["head_low"] = True
                self.assertTrue(test(pending))
            return self.final

        self.wait.side_effect = advance
        duck.rest(True)
        self.command.assert_called_once_with("rest", on=True, deep=True)

    def test_relax_will_not_drop_a_high_head(self):
        self.status.return_value = pose("stand", head_low=False)
        with patch.object(duck.walk, "stop"), self.assertRaises(RuntimeError):
            duck.run(duck.argparse.Namespace(action="relax"))
        self.command.assert_not_called()

    def test_update_validates_client_before_replacement(self):
        import tempfile

        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "stage").mkdir()
            (folder / "stage/duck").write_text("broken python(")
            (folder / "stage/walk.py").write_text("valid = True")
            (folder / "walk.py").write_text("old = True")
            with patch.object(duck, "root", folder), self.assertRaises(SyntaxError):
                duck.update_client()
            self.assertEqual((folder / "walk.py").read_text(), "old = True")
            self.command.assert_not_called()

    def test_rest_masks(self):
        for deep, n in [(True, 0), (False, 4)]:
            self.final = pose(
                "sit", rest={"deep": deep}, phase="resting", torque_ids=list(range(n))
            )
            self.stop.return_value = self.final
            self.assertEqual(len(duck.rest(deep)["torque_ids"]), n)
        self.command.assert_not_called()


if __name__ == "__main__":
    unittest.main()
