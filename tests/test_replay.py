"""Exercise the recorded route and inject bus failures without a serial port."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import replay
from tests.test_lerobot_check import CAPTURE, ReadOnlyBus


class Bus(ReadOnlyBus):
    def __init__(self, data):
        super().__init__(json.loads(CAPTURE.read_text()))
        for j, state in self.motors.items():
            state.update(position=data["samples"][-1][j], goal=0)
        self.writes = []
        self.fault = None
        self.energized = False

    def sync_read(self, register, *, normalize):
        assert normalize is False and self.is_connected
        if register in ("Torque_Limit", "Goal_Position"):
            key = "goal" if register == "Goal_Position" else "torque_limit"
            return {j: s[key] for j, s in self.motors.items()}
        if register in ("Max_Torque_Limit", "CW_Dead_Zone", "CCW_Dead_Zone", "Minimum_Startup_Force",
                        "P_Coefficient", "I_Coefficient", "D_Coefficient", "Present_Load", "Present_Current"):
            return {j: i for i, j in enumerate(replay.JOINTS)}
        return super().sync_read(register, normalize=normalize)

    def sync_write(self, register, values, *, normalize):
        assert normalize is False and self.is_connected and set(values) <= set(replay.BODY)
        self.writes.append((register, values))
        for j, v in values.items():
            m = self.motors[j]
            if register == "Goal_Position":
                if self.fault != "lost_preload":
                    m["goal"] = v
                if self.fault == "auto":
                    m["torque"] = 1
                if m["torque"] and self.fault != "stall":
                    m["position"] = v
            elif register == "Torque_Limit":
                assert v <= m["torque_limit"] and m["goal"] == m["position"]
                if self.fault != "ignored_limit":
                    m["torque_limit"] = v
            elif register == "Torque_Enable":
                if v:
                    assert m["position"] == m["goal"] and m["torque_limit"] <= replay.CAP
                    self.energized = True
                if self.fault != "no_enable" and not (self.fault == "stuck" and self.energized and not v):
                    m["torque"] = v
            else:
                raise AssertionError(register)
        if self.energized and register == "Goal_Position":
            if self.fault == "lost_reply":
                raise OSError("serial failure")
            if self.fault == "interrupt":
                raise KeyboardInterrupt
            if self.fault == "voltage":
                self.motors["shoulder_pan"]["voltage"] = 4.4
            if self.fault == "slip":
                self.motors["elbow_flex"]["position"] -= 30


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.data = replay.load_route()
        self.bus = Bus(self.data)
        self.robot = SimpleNamespace(bus=self.bus, calibration=self.bus.reference)
        self.report = {}
        self.now = 0
        self.enterContext(redirect_stdout(io.StringIO()))
        self.enterContext(patch("sys.stdin.isatty", return_value=True))
        self.prompt = self.enterContext(patch("builtins.input", return_value="RUN SHORT"))
        self.enterContext(patch("replay.time.monotonic", side_effect=lambda: self.now))
        self.enterContext(patch("replay.time.sleep", side_effect=self.tick))

    def tick(self, delay):
        self.now += delay

    def run_trial(self):
        replay.run(self.robot, self.data, self.report, True)

    def test_default_never_opens_port(self):
        with patch("sys.argv", ["replay.py"]), patch("replay.make_follower") as make:
            self.assertEqual(replay.main(), 0)
            make.assert_not_called()

    def test_unreviewed_file(self):
        with patch.object(replay.Path, "read_text", return_value="{}"):
            with self.assertRaises(ValueError):
                replay.load_route()

    def test_real_route_preview(self):
        plan = replay.preview(self.data)
        previous = self.data["samples"][replay.START]
        for goal in plan:
            self.assertLessEqual(replay.distance(previous, goal), replay.STEP)
            self.assertNotIn("gripper", goal)
            previous = goal
        self.assertEqual(min(p["shoulder_lift"] for p in plan), 822)
        self.assertEqual(replay.distance(previous, self.data["samples"][-1]), 0)
        self.assertEqual(len(plan), 1204)

    def test_check_does_not_write(self):
        replay.run(self.robot, self.data, self.report, False)
        self.assertFalse(self.bus.writes)
        self.prompt.assert_not_called()
        self.assertEqual(self.report["joint_settings"]["P_Coefficient"],
                         {"shoulder_lift": 1, "elbow_flex": 2})
        self.assertTrue(self.bus.closed)

    def test_inspection_interrupted_before_any_write(self):
        read = self.bus.sync_read

        def interrupt(register, *, normalize):
            if register == "CW_Dead_Zone":
                raise OSError("read failed")
            return read(register, normalize=normalize)

        self.bus.sync_read = interrupt
        with self.assertRaisesRegex(OSError, "read failed"):
            replay.run(self.robot, self.data, self.report, False)
        self.assertFalse(self.bus.writes)
        self.assertTrue(self.bus.closed)

    def test_cancel(self):
        self.prompt.return_value = ""
        with self.assertRaisesRegex(ValueError, "Cancelled"):
            self.run_trial()
        self.assertFalse(self.bus.writes)

    def test_preflight_rejects_unsafe_start(self):
        for joint, field, value in [("shoulder_lift", "position", 822),
                                    ("elbow_flex", "position", 2900),
                                    ("wrist_roll", "torque", 1),
                                    ("gripper", "position", 2300)]:
            with self.subTest(field=field, joint=joint):
                self.bus = self.robot.bus = Bus(self.data)
                self.robot.calibration = self.bus.reference
                self.bus.motors[joint][field] = value
                with self.assertRaises(ValueError):
                    self.run_trial()
                self.assertFalse(self.bus.writes)

    def test_shift_during_confirmation(self):
        def shift(_):
            self.bus.motors["shoulder_pan"]["position"] += 8
            return "RUN SHORT"
        self.prompt.side_effect = shift
        with self.assertRaisesRegex(ValueError, "changed"):
            self.run_trial()
        self.assertFalse(self.bus.writes)

    def test_round_trip_both_preload_behaviors(self):
        for fault in (None, "auto"):
            self.bus = self.robot.bus = Bus(self.data)
            self.bus.fault = fault
            self.bus.motors["wrist_roll"]["torque_limit"] = 200
            self.run_trial()
            self.assertTrue(self.bus.closed)
            self.assertTrue(self.report["confirmed"]["off_verified"])
            self.assertEqual(self.bus.motors["wrist_roll"]["torque_limit"], 200)
            goals = [g for k, g in self.bus.writes if k == "Goal_Position"]
            self.assertEqual(goals, goals[::-1])
            self.assertEqual(goals[0]["shoulder_lift"], 836)
            self.assertEqual(max(g["shoulder_lift"] for g in goals), 939)
            self.assertEqual(min(g["elbow_flex"] for g in goals), 3048)
            self.assertTrue(all(replay.distance(a, b) <= 6 for a, b in zip(goals, goals[1:])))
            self.assertTrue(all(g["wrist_flex"] == 2894 for g in goals))

    def test_faults_release_body(self):
        for fault in ("no_enable", "lost_preload", "ignored_limit", "stall", "lost_reply",
                      "interrupt", "voltage", "slip"):
            with self.subTest(fault=fault):
                self.bus = self.robot.bus = Bus(self.data)
                self.bus.fault = fault
                with self.assertRaises((RuntimeError, OSError, KeyboardInterrupt)):
                    self.run_trial()
                self.assertTrue(self.bus.closed)
                self.assertTrue(self.report["confirmed"]["off_verified"])
                self.assertEqual(self.bus.writes[-1], ("Torque_Enable", dict.fromkeys(replay.BODY, 0)))
                if fault in ("no_enable", "lost_preload", "ignored_limit"):
                    self.assertEqual(sum(k == "Goal_Position" for k, _ in self.bus.writes), 1)

    def test_offline_trial_review_old_report_and_later_read_only_check(self):
        self.bus.fault = "stall"
        with self.assertRaises(TimeoutError) as error:
            self.run_trial()
        self.report.update(mode="short-trial", error=f"TimeoutError: {error.exception}")
        rows = self.report["confirmed"]["samples"]
        self.assertGreater(rows[-1]["goal_elapsed_s"], replay.STEP_TIMEOUT)
        for row in rows:
            row.pop("goal_elapsed_s", None)
            row.pop("Present_Load", None)
            row.pop("Present_Current", None)
        with tempfile.TemporaryDirectory() as folder:
            routes = Path(folder) / "routes"
            routes.mkdir()
            (routes / "trial-1.json").write_text(json.dumps(self.report))
            (routes / "trial-2.json").write_text(json.dumps({"mode": "start-check"}))
            output = io.StringIO()
            with patch("sys.argv", ["replay.py", "--last-trial"]), \
                    patch.object(replay, "OUTPUTS", Path(folder)), \
                    patch("replay.load_route") as load, patch("replay.make_follower") as make, \
                    redirect_stdout(output):
                self.assertEqual(replay.main(), 0)
                load.assert_not_called()
                make.assert_not_called()
            text = output.getvalue()
            self.assertIn("trial-1.json", text)
            self.assertIn("out goal #8", text)
            self.assertIn("shoulder_lift last readings", text)
            self.assertIn("elbow_flex last readings", text)
            self.assertIn("Torque off verified at exit = True", text)

    def test_review_partial_and_late_feedback(self):
        self.run_trial()
        self.report["error"] = "TimeoutError: Tracking timeout at back."
        rows = self.report["confirmed"]["samples"]
        output = io.StringIO()
        with redirect_stdout(output):
            replay.summarize_trial(self.report)
            rows[-1]["Moving"]["wrist_roll"] = 1
            replay.summarize_trial(self.report)
            rows.append({"stage": "back"})
            replay.summarize_trial(self.report)
        self.assertIn("Deadline checked before accepting feedback", output.getvalue())
        self.assertIn("Moving flag still set", output.getvalue())
        self.assertIn("No complete final travel reading", output.getvalue())

    def test_review_no_trial(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(replay.last_trial(Path(folder)), 1)

    def test_december_feedback_stops_qualifying_as_soon_as_elbow_stops(self):
        # Last four distinct goals from trial-20261229-144309-175911.
        path = replay.trial_path(self.data["samples"], self.data["samples"][-1], self.data["reference"])
        rows = []
        for i, (t, shoulder, elbow) in enumerate([
                (0.532, 841, 3140), (0.594, 845, 3135),
                (0.657, 848, 3132), (0.719, 852, 3131)], 7):
            rows.append(dict(t=t, stage="out", goal=path[i],
                             Present_Position=dict(path[i], shoulder_lift=shoulder, elbow_flex=elbow)))
        self.assertEqual(path[10]["elbow_flex"], 3115)
        self.assertTrue(replay.elbow_tracking(rows, path[11]))
        self.assertFalse(replay.elbow_tracking(rows, None))
        self.assertFalse(replay.elbow_tracking(rows, path[9]))
        self.assertFalse(replay.elbow_tracking(rows, path[12]))
        self.assertFalse(replay.elbow_tracking(rows + [dict(rows[-1], t=0.782)], path[11]))
        self.assertFalse(replay.elbow_tracking([dict(rows[0], t=0.4)] + rows[1:], path[11]))
        for j, v in [("shoulder_lift", 846), ("wrist_roll", 2010), ("elbow_flex", 3132)]:
            changed = dict(rows[-1], Present_Position={**rows[-1]["Present_Position"], j: v})
            self.assertFalse(replay.elbow_tracking(rows[:-1] + [changed], path[11]))
        for positions in [(3131, 3130, 3132, 3131), (3134, 3133, 3132, 3131),
                          (3140, 3135, 3131, 3131), (3141, 3136, 3133, 3132)]:
            changed = [dict(row, Present_Position=dict(row["Present_Position"], elbow_flex=x))
                       for row, x in zip(rows, positions)]
            self.assertFalse(replay.elbow_tracking(changed, path[11]))

    def simulate_december(self, freeze):
        # Only the first ten outbound readings are from hardware. The continuation is synthetic.
        feedback = iter([(836, 3142)] * 6 + [(841, 3140), (845, 3135), (848, 3132), (852, 3131)])
        write = self.bus.sync_write
        def respond(register, values, *, normalize):
            write(register, values, normalize=normalize)
            if self.bus.energized and register == "Goal_Position":
                pair = next(feedback, None)
                if pair:
                    self.bus.motors["shoulder_lift"]["position"] = pair[0]
                    self.bus.motors["elbow_flex"]["position"] = pair[1]
                elif freeze:
                    self.bus.motors["elbow_flex"]["position"] = 3131
        self.bus.sync_write = respond

    def test_feedback_can_catch_up(self):
        self.simulate_december(False)
        self.run_trial()
        rows = self.report["confirmed"]["samples"]
        self.assertEqual([r["goal"]["elbow_flex"] for r in rows
                          if r.get("continued_with_elbow_lag")], [3115])
        self.assertEqual(rows[-1]["stage"], "back")
        self.assertTrue(self.report["confirmed"]["off_verified"])

    def test_one_more_step_only_if_elbow_then_freezes(self):
        self.simulate_december(True)
        with self.assertRaisesRegex(TimeoutError, "Tracking timeout"):
            self.run_trial()
        self.assertEqual(self.report["confirmed"]["samples"][-1]["goal"]["elbow_flex"], 3110)
        self.assertTrue(self.report["confirmed"]["off_verified"])

    def test_second_trial_plateau_never_advances(self):
        # 14:48 trial began at 3132. Reproduce its final shoulder and stationary elbow.
        self.bus.motors["shoulder_lift"]["position"] = 862
        self.bus.motors["elbow_flex"]["position"] = 3132
        write = self.bus.sync_write

        def respond(register, values, *, normalize):
            write(register, values, normalize=normalize)
            if self.bus.energized and register == "Goal_Position":
                self.bus.motors["elbow_flex"]["position"] = 3132
                self.bus.motors["shoulder_lift"]["position"] = min(869, values["shoulder_lift"])

        self.bus.sync_write = respond
        with self.assertRaisesRegex(TimeoutError, "Tracking timeout") as error:
            self.run_trial()
        self.report["error"] = f"TimeoutError: {error.exception}"
        feedback = self.report["confirmed"]
        self.assertTrue(feedback["off_verified"])
        self.assertEqual(feedback["samples"][-1]["goal"]["elbow_flex"], 3115)
        self.assertFalse(any(r.get("continued_with_elbow_lag") for r in feedback["samples"]))
        output = io.StringIO()
        with redirect_stdout(output):
            replay.summarize_trial(self.report)
        self.assertIn("elbow_flex stayed at 3132", output.getvalue())
        self.assertIn("elbow_flex last raw (load, current)", output.getvalue())

    def test_stuck_enable_warns(self):
        self.bus.fault = "stuck"
        with self.assertRaisesRegex(RuntimeError, "Cut motor power"):
            self.run_trial()
        self.assertFalse(self.report["confirmed"]["off_verified"])
        self.assertTrue(self.bus.closed)
