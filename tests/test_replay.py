"""Exercise the recorded route and inject bus failures without a serial port."""
from contextlib import redirect_stdout
import io
import json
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

    def test_stuck_enable_warns(self):
        self.bus.fault = "stuck"
        with self.assertRaisesRegex(RuntimeError, "Cut motor power"):
            self.run_trial()
        self.assertFalse(self.report["confirmed"]["off_verified"])
        self.assertTrue(self.bus.closed)
