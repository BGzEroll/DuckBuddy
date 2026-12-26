"""Agent command tests use recorded state shapes only. No IPC or hardware."""

from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
import unittest
from unittest.mock import patch

loader = SourceFileLoader("duck", str(Path(__file__).with_name("duck")))
duck = module_from_spec(spec_from_loader(loader.name, loader))
loader.exec_module(duck)


def pose(policy="stand", **fields):
    return dict(
        dict(
            policy=policy,
            rest={},
            enabled=True,
            seated=policy == "sit",
            gyro=[0.0, 0.0, 0.0],
            safety={"gravity": [0.0, 0.0, -1.0], "fallen": False},
            torque_ids=list(range(10, 24)),
            phase=policy,
        ),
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
        f = self.final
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
        duck.stand(True)
        self.rpc.assert_called_once_with("gateway.staged")
        self.command.assert_not_called()
        duck.stand()
        self.command.assert_called_once_with("do", skill="sit_toggle")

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
