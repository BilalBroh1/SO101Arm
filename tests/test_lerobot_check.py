"""Exercise the LeRobot check with a read-only bus and real recorded positions."""
from contextlib import redirect_stdout
from dataclasses import make_dataclass
import io
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

from check_lerobot import GRIPPER_REGISTERS, inspect_follower, read_follower


CAPTURE = Path(__file__).parent / "milestone2testset1/arm-20261229-001213-601041.json"
Calibration = make_dataclass("Calibration", "id drive_mode homing_offset range_min range_max".split())


class ReadOnlyBus:
    def __init__(self, report):
        self.motors = report["initial"]
        self.reference = {k: Calibration(**v) for k, v in report["reference"].items()}
        self.is_connected = False
        self.closed = False

    def connect(self):
        self.is_connected = True

    def disconnect(self, *, disable_torque):
        if disable_torque:
            raise AssertionError("The diagnostic must not change torque")
        self.closed = True
        self.is_connected = False

    def read_calibration(self):
        return self.reference

    def sync_read(self, register, *, normalize):
        assert not normalize and self.is_connected
        key = {"Present_Position": "position", "Present_Temperature": "temperature",
               "Present_Voltage": "voltage", "Operating_Mode": "mode",
               "Torque_Enable": "torque", "Moving": "moving", "Status": "status"}[register]
        scale = 10 if key == "voltage" else 1
        return {k: round(v[key] * scale) for k, v in self.motors.items()}

    def read(self, register, motor, *, normalize):
        assert motor == "gripper" and not normalize and self.is_connected
        return self.motors[motor]["torque_limit"] if register == "Torque_Limit" else 0


class TestLeRobotCheck(unittest.TestCase):
    def setUp(self):
        self.bus = ReadOnlyBus(json.loads(CAPTURE.read_text()))
        self.robot = SimpleNamespace(bus=self.bus, calibration=self.bus.reference.copy())
        self.report = {}

    def run_check(self):
        with redirect_stdout(io.StringIO()):
            inspect_follower(self.robot, self.report)

    def test_read_only(self):
        self.run_check()
        self.assertEqual(self.report["readings"]["Present_Position"]["gripper"], 2165)
        self.assertEqual(set(self.report["gripper_raw"]), set(GRIPPER_REGISTERS))
        self.assertEqual(self.report["gripper_raw"]["Torque_Limit"], 150)
        self.assertTrue(self.bus.closed)

    def test_sweep_preflight_accepts_existing_hold_only_when_requested(self):
        for state in self.bus.motors.values():
            state["torque"] = 1
        self.bus.connect()
        with redirect_stdout(io.StringIO()):
            read_follower(self.robot, self.report, allow_enabled=True)
        self.assertEqual(self.report["issues"], [])
        with redirect_stdout(io.StringIO()), self.assertRaisesRegex(ValueError, "Torque_Enable"):
            read_follower(self.robot, self.report)

    def test_bad_calibration_and_torque_reported_without_writes(self):
        self.bus.reference["gripper"] = self.bus.reference["wrist_roll"]
        self.bus.motors["elbow_flex"]["torque"] = 1
        with self.assertRaisesRegex(ValueError, "Torque_Enable"):
            self.run_check()
        self.assertIn("gripper calibration mismatch", self.report["issues"])
        self.assertTrue(self.bus.closed)

    def test_read_failure_disconnects(self):
        def fail():
            raise OSError("lost connection")

        self.bus.read_calibration = fail
        with self.assertRaises(OSError):
            self.run_check()
        self.assertTrue(self.bus.closed)
        self.assertIn("Present_Position", self.report["readings"])

    def test_no_calibration_no_connection(self):
        self.robot.calibration.clear()
        with self.assertRaisesRegex(ValueError, "calibration"):
            self.run_check()
        self.assertFalse(self.bus.is_connected)
        self.assertFalse(self.bus.closed)
