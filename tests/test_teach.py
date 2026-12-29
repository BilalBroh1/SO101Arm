"""Use only a simulated bus with no write or torque methods."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import teach
from tests.test_lerobot_check import CAPTURE, ReadOnlyBus


class TeachTests(unittest.TestCase):
    def setUp(self):
        self.bus = ReadOnlyBus(json.loads(CAPTURE.read_text()))
        self.robot = SimpleNamespace(bus=self.bus, calibration=self.bus.reference)
        self.output = io.StringIO()
        self.enterContext(redirect_stdout(self.output))
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.object(teach, "OUTPUTS", self.folder))
        self.make = self.enterContext(patch.object(teach, "make_follower", return_value=self.robot))
        self.enterContext(patch("sys.stdin.isatty", return_value=True))
        self.enterContext(patch("builtins.input", return_value=""))
        self.enterContext(patch("teach.time.sleep"))
        self.enterContext(patch("teach.time.monotonic", side_effect=(i/40 for i in range(6000))))

    def run_cli(self, *args):
        with patch("sys.argv", ["teach.py", *args]):
            return teach.main()

    def read_route(self):
        return json.loads(next((self.folder / "routes").glob("route-*.json")).read_text())

    def test_full_route_and_offline_review(self):
        pan = self.bus.motors["shoulder_pan"]
        start = pan["position"]
        frames = iter([0]*30 + [100]*30 + [200]*30 + [0]*30)

        def next_frame():
            offset = next(frames, None)
            if offset is None:
                return True
            pan["position"] = start + offset
            return False

        with patch("teach.enter_pressed", side_effect=next_frame):
            self.assertEqual(self.run_cli(), 0)
        self.assertTrue(self.bus.closed)
        data = self.read_route()
        self.assertTrue(data["completed"])
        self.assertEqual(data["review"]["spans"]["shoulder_pan"], 200)
        self.assertEqual(data["review"]["spans"]["gripper"], 0)
        self.assertEqual(len(data["review"]["pause_indices"]), 4)
        self.assertFalse(data["review"]["notes"])
        self.assertEqual(self.run_cli("--review", str(next((self.folder / "routes").iterdir()))), 0)
        self.make.assert_called_once()

    def test_torque_at_start(self):
        self.bus.motors["elbow_flex"]["torque"] = 1
        self.assertEqual(self.run_cli(), 1)
        self.assertTrue(self.bus.closed)
        self.assertEqual(self.read_route()["samples"], [])
        self.assertNotIn("RECORDING", self.output.getvalue())

    def check_abort(self, change, error):
        with patch("teach.enter_pressed", side_effect=change):
            self.assertEqual(self.run_cli(), 1)
        self.assertTrue(self.bus.closed)
        data = self.read_route()
        self.assertFalse(data["completed"])
        self.assertIn(error, data["error"])
        self.assertEqual(len(data["samples"]), 2)

    def test_torque_during_route(self):
        self.check_abort(lambda: self.bus.motors["gripper"].update(torque=1), "Torque_Enable")

    def test_fault_during_route(self):
        self.check_abort(lambda: self.bus.motors["wrist_roll"].update(status=1), "Status")

    def test_bad_position(self):
        self.check_abort(lambda: self.bus.motors["elbow_flex"].update(position=0), "outside")

    def test_lost_connection(self):
        def lose_connection():
            self.bus.sync_read = unittest.mock.Mock(side_effect=OSError("lost bus"))
        self.check_abort(lose_connection, "lost bus")

    def test_cancel(self):
        self.check_abort(KeyboardInterrupt(), "KeyboardInterrupt")

    def test_timeout(self):
        with patch("teach.MAX_SECONDS", 0.08):
            self.check_abort(lambda: False, "timed out")

    def test_no_motion_and_gap(self):
        rows = [dict(t=t, **dict.fromkeys(teach.JOINTS, 2000)) for t in [0, 0.05, 0.5]]
        notes = teach.review({"samples": rows})["notes"]
        self.assertTrue(any("gap" in note for note in notes))
        self.assertTrue(any("movement" in note for note in notes))
        with self.assertRaises(ValueError):
            teach.review({"samples": rows[::-1]})

    def test_compare_failure_offline(self):
        folder = self.folder / "arm"
        folder.mkdir()
        row = dict(stage="hold", Torque_Enable=0, Torque_Limit=150, Goal_Position=2036)
        data = dict(mode="lerobot-gripper-compare", movement=dict(
            samples=[row], start=2036, target=2052, torque_off_verified=True))
        (folder / "arm-1.json").write_text(json.dumps(data))
        (folder / "arm-2.json").write_text("{}")
        self.assertEqual(self.run_cli("--last-check"), 0)
        self.make.assert_not_called()
        text = self.output.getvalue()
        self.assertIn("Torque_Enable  read 0  expected 1 <-- mismatch", text)
        self.assertIn("Opening sample recorded = False", text)
        self.assertIn("verified during cleanup = True", text)
