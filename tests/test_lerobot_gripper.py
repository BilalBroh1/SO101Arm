"""Fault-inject the operator-confirmed LeRobot test without a serial port."""
from contextlib import redirect_stdout
import io
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from check_lerobot import inspect_follower
from tests.test_lerobot_check import CAPTURE, ReadOnlyBus


class GripperBus(ReadOnlyBus):
    def __init__(self):
        super().__init__(json.loads(CAPTURE.read_text()))
        self.motors["gripper"].update(position=2263, torque_limit=500)
        self.reg = dict(Present_Position=2263, Goal_Position=0, Torque_Limit=500,
                        Torque_Enable=0, Present_Temperature=27, Present_Voltage=54,
                        Max_Torque_Limit=500, CW_Dead_Zone=1, CCW_Dead_Zone=1,
                        Minimum_Startup_Force=16, P_Coefficient=16, D_Coefficient=32)
        self.writes = []
        self.stall = False
        self.ignore_limit = False
        self.lost_goal = None
        self.stuck = False

    def read(self, register, motor, *, normalize):
        assert self.is_connected and motor == "gripper" and not normalize
        return self.reg.get(register, 0)

    def sync_write(self, register, values, *, normalize):
        assert self.is_connected and register == "Goal_Position" and not normalize
        assert set(values) == {"gripper"}
        goal = values["gripper"]
        self.writes.append((register, goal))
        self.reg.update(Torque_Enable=1, Goal_Position=goal)
        if goal == self.lost_goal:
            raise OSError("Lost response")
        if not self.stall:
            self.reg["Present_Position"] = goal

    def write(self, register, motor, value, *, normalize):
        assert self.is_connected and motor == "gripper" and not normalize
        assert (register, value) in (("Torque_Limit", 150), ("Torque_Enable", 0))
        self.writes.append((register, value))
        if register == "Torque_Limit":
            assert self.reg["Torque_Enable"] == 0
            assert self.reg["Present_Position"] == self.reg["Goal_Position"]
            if self.ignore_limit:
                return
        if register == "Torque_Enable" and self.stuck:
            return
        self.reg[register] = value


class TestOpening(unittest.TestCase):
    def setUp(self):
        self.bus = GripperBus()
        self.robot = SimpleNamespace(bus=self.bus, calibration=self.bus.reference)
        self.report = {}

    def run_trace(self, answer="OPEN 6", interactive=True, *, compare=False):
        with patch("sys.stdin.isatty", return_value=interactive), \
             patch("builtins.input", return_value=answer), \
             patch("lerobot_gripper.time.sleep"), redirect_stdout(io.StringIO()):
            inspect_follower(self.robot, self.report, powered=True, compare=compare)

    def test_cold_boot(self):
        self.run_trace()
        self.assertEqual(self.bus.writes, [
            ("Goal_Position", 2263), ("Torque_Enable", 0), ("Torque_Limit", 150),
            ("Goal_Position", 2263), ("Goal_Position", 2271), ("Torque_Enable", 0)])
        self.assertTrue(self.report["movement"]["torque_off_verified"])
        self.assertTrue(self.bus.closed)

    def test_lower_limit_is_preserved(self):
        self.bus.reg["Torque_Limit"] = 100
        self.run_trace()
        self.assertEqual(self.bus.writes, [
            ("Goal_Position", 2263), ("Goal_Position", 2271), ("Torque_Enable", 0)])

    def test_invalid_setup_no_writes(self):
        for key, value in [("Goal_Position", 2100), ("Acceleration", 2), ("Torque_Limit", 501),
                           ("Goal_Time", 10), ("Max_Torque_Limit", 1000), ("Goal_Velocity", 1),
                           ("Torque_Enable", 1), ("Present_Position", 2270)]:
            with self.subTest(key=key):
                self.setUp()
                self.bus.reg[key] = value
                with self.assertRaises((ValueError, RuntimeError)):
                    self.run_trace()
                self.assertFalse(self.bus.writes)

    def test_no_confirmation(self):
        for answer, interactive in [("", True), ("OPEN 6", False), ("yes", True)]:
            with self.assertRaises(ValueError):
                self.run_trace(answer, interactive)
            self.assertFalse(self.bus.writes)

    def test_stall(self):
        self.bus.stall = True
        with self.assertRaisesRegex(RuntimeError, "Opening stopped"):
            self.run_trace()
        self.assertEqual(self.bus.writes.count(("Goal_Position", 2271)), 1)
        self.assertEqual(self.bus.reg["Torque_Enable"], 0)
        self.assertEqual(self.report["movement"]["samples"][-1]["Present_Position"], 2263)

    def test_limit_ignored(self):
        self.bus.ignore_limit = True
        with self.assertRaisesRegex(RuntimeError, "mismatch"):
            self.run_trace()
        self.assertNotIn(("Goal_Position", 2271), self.bus.writes)
        self.assertEqual(self.bus.reg["Torque_Enable"], 0)

    def test_lost_response(self):
        for goal in (2263, 2271):
            with self.subTest(goal=goal):
                self.setUp()
                self.bus.lost_goal = goal
                with self.assertRaises(OSError):
                    self.run_trace()
                self.assertEqual(self.bus.writes.count(("Goal_Position", goal)), 1)
                self.assertTrue(self.report["movement"]["torque_off_verified"])
                self.assertEqual(self.bus.writes[-1], ("Torque_Enable", 0))

    def test_no_release(self):
        self.bus.stuck = True
        with self.assertRaisesRegex(RuntimeError, "disconnect motor power"):
            self.run_trace()
        self.assertFalse(self.report["movement"]["torque_off_verified"])
        self.assertNotIn(("Goal_Position", 2271), self.bus.writes)
        self.assertTrue(self.bus.closed)

    def test_all_starting_positions(self):
        from check_lerobot import read_follower
        from lerobot_gripper import trace

        self.bus.connect()
        with redirect_stdout(io.StringIO()):
            read_follower(self.robot, self.report)
        with patch("lerobot_gripper.time.sleep", new=lambda _: None):
            for start in range(4096):
                self.report["readings"]["Present_Position"]["gripper"] = start
                self.bus.reg.update(Present_Position=start, Goal_Position=0, Torque_Limit=500, Torque_Enable=0)
                self.bus.writes.clear()
                if not 2005 <= start <= 3413:
                    with self.assertRaises(ValueError):
                        trace(self.bus, self.report, {})
                    self.assertFalse(self.bus.writes)
                    continue
                trace(self.bus, self.report, {})
                self.assertEqual(self.bus.reg["Torque_Enable"], 0)
                self.assertEqual(self.bus.reg["Present_Position"], start + 8)
                self.assertEqual(self.bus.reg["Torque_Limit"], 150)

    def test_lose_each_individual_read(self):
        from check_lerobot import read_follower
        from lerobot_gripper import trace

        self.bus.connect()
        with redirect_stdout(io.StringIO()):
            read_follower(self.robot, self.report)
        with patch("lerobot_gripper.time.sleep", new=lambda _: None):
            for fail in range(1, 120):
                bus = GripperBus()
                bus.connect()
                original = bus.read
                calls = []

                def fail_one(*args, **kwargs):
                    calls.append(len(bus.writes))
                    if len(calls) == fail:
                        raise OSError("single lost reading")
                    return original(*args, **kwargs)

                bus.read = fail_one
                try:
                    trace(bus, self.report, {})
                except OSError:
                    self.assertTrue(all(w == ("Torque_Enable", 0) for w in bus.writes[calls[fail - 1]:]))
                self.assertEqual(bus.reg["Torque_Enable"], 0)
                if len(calls) < fail:
                    self.assertGreater(fail, 80)
                    return
            self.fail("Fault sweep did not cover every read")

    def replay_opening(self, tail):
        # Recorded desktop samples, followed by a simulated continuation.
        samples = iter([(2069, 1, 0, 0), (2070, 0, 0, -32), (2073, 0, 50, -24)] + tail)
        self.bus.reg["Present_Position"] = 2069
        self.bus.motors["gripper"]["position"] = 2069
        read = self.bus.read

        def scripted(register, motor, *, normalize):
            if register == "Present_Position" and self.bus.reg["Goal_Position"] == 2077:
                position, moving, speed, load = next(samples)
                self.bus.reg.update(Present_Position=position, Moving=moving,
                                    Present_Velocity=speed, Present_Load=load)
            return read(register, motor, normalize=normalize)

        self.bus.read = scripted
        try:
            self.run_trace()
        finally:
            self.assertEqual(self.bus.writes.count(("Goal_Position", 2077)), 1)
            self.assertEqual(self.bus.writes[-1], ("Torque_Enable", 0))
            self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_delayed_settling(self):
        self.replay_opening([(2075, 0, 12, -10), (2076, 0, 0, -4), (2077, 0, 0, 0)])
        rows = [r for r in self.report["movement"]["samples"] if r["stage"] == "open"]
        self.assertEqual([r["Present_Position"] for r in rows], [2069, 2070, 2073, 2075, 2076, 2077])

    def test_partial_travel_stays_outside_tolerance(self):
        with self.assertRaisesRegex(RuntimeError, "Opening stopped at 2073"):
            self.replay_opening([(2073, 0, 0, -24)] * 2)

    def test_nonzero_velocity_cannot_pass_even_if_moving_flag_clears(self):
        with self.assertRaisesRegex(RuntimeError, "did not settle"):
            self.replay_opening([(2077, 0, 50, 0)] * 4)

    def test_reversal_and_overshoot(self):
        for position in (2071, 2081):
            with self.subTest(position=position):
                self.setUp()
                with self.assertRaisesRegex(RuntimeError, "reversed|overshot"):
                    self.replay_opening([(position, 0, 0, 0)])

    def test_slow_serial_response_releases(self):
        with patch("lerobot_gripper.time.monotonic", side_effect=[0, 0, 0, 0.1, 0.43]):
            with self.assertRaisesRegex(RuntimeError, "did not settle"):
                self.replay_opening([])

    def test_comparison_requires_matching_limit_and_own_confirmation(self):
        for limit in (100, 500):
            self.bus.reg["Torque_Limit"] = limit
            with self.assertRaisesRegex(ValueError, "previous limit"):
                self.run_trace("OPEN 16", compare=True)
        self.bus.reg["Torque_Limit"] = 150
        with self.assertRaisesRegex(ValueError, "Cancelled"):
            self.run_trace("OPEN 6", compare=True)
        self.assertEqual(self.bus.writes, [])

    def test_comparison_uses_larger_end_stop_margin(self):
        self.bus.reg.update(Torque_Limit=150, Present_Position=3406)
        self.bus.motors["gripper"]["position"] = 3406
        with self.assertRaisesRegex(ValueError, "end stop"):
            self.run_trace("OPEN 16", compare=True)
        self.assertFalse(self.bus.writes)

    def test_comparison_one_opening_with_unchanged_tolerance(self):
        for travel in (0, 8, 12, 13, 16, 19, 20):
            with self.subTest(travel=travel):
                self.setUp()
                self.bus.reg.update(Present_Position=2077, Goal_Position=2081, Torque_Limit=150)
                self.bus.motors["gripper"]["position"] = 2077
                write = self.bus.sync_write

                def move(register, values, *, normalize):
                    write(register, values, normalize=normalize)
                    if values["gripper"] == 2093:
                        self.bus.reg["Present_Position"] = 2077 + travel

                self.bus.sync_write = move
                if abs(travel - 16) <= 3:
                    self.run_trace("OPEN 16", compare=True)
                else:
                    with self.assertRaises(RuntimeError):
                        self.run_trace("OPEN 16", compare=True)
                self.assertEqual(self.bus.writes, [
                    ("Goal_Position", 2077), ("Goal_Position", 2093), ("Torque_Enable", 0)])
                self.assertTrue(self.report["movement"]["torque_off_verified"])
