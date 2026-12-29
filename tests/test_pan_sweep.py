import unittest
from unittest.mock import patch
import pan_sweep as pan
from check_lerobot import JOINTS


class Bus:
    def __init__(self):
        self.position = self.goal = 2019
        self.torque = 0
        self.writes = []
        self.stall = False
        self.other_torque = 0

    def read(self, name, motor, *, normalize):
        assert motor == pan.PAN and normalize is False
        return dict(Present_Position=self.position, Goal_Position=self.goal,
                    Torque_Enable=self.torque, Torque_Limit=350, Status=0,
                    Present_Voltage=54, Present_Temperature=27, Moving=0)[name]

    def sync_read(self, name, *, normalize):
        return {j: self.torque if j == pan.PAN else self.other_torque for j in JOINTS}

    def write(self, name, motor, value, *, normalize):
        assert motor == pan.PAN and normalize is False
        self.writes.append((name, value))
        if name == 'Torque_Enable':
            self.torque = value
        elif name == 'Goal_Position':
            self.goal = value
            self.torque = 1
            if not self.stall:
                self.position = value
        else:
            raise AssertionError(name)


class TestPanSweep(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.enterContext(patch('pan_sweep.time.monotonic', side_effect=lambda: self.now))
        self.enterContext(patch('pan_sweep.time.sleep', side_effect=self.tick))

    def tick(self, delta):
        self.now += delta

    def test_outward_and_return(self):
        for direction in (1, -1):
            bus, report = Bus(), {}
            pan.execute(bus, report, direction)
            self.assertEqual(report['target'], 2019+direction*281)
            self.assertEqual(report['outward_position'], report['target'])
            self.assertEqual(report['return_position'], 2019)
            self.assertEqual(bus.position, 2019)
            self.assertTrue(report['torque_off_verified'])
            goals = [v for r,v in bus.writes if r == 'Goal_Position']
            self.assertTrue(all(abs(b-a)<=6 for a,b in zip(goals,goals[1:])))
            self.assertEqual(bus.writes[-1], ('Torque_Enable', 0))

    def test_bound_violation_no_writes(self):
        bus = Bus()
        bus.position = 2900
        with self.assertRaises(ValueError):
            pan.execute(bus, {})
        self.assertFalse(bus.writes)

    def test_existing_powered_hold_sweeps_and_stays_powered(self):
        bus, report = Bus(), {}
        bus.torque = bus.other_torque = 1
        pan.execute(bus, report)
        self.assertEqual(report['target'], 2300)
        self.assertEqual(report['return_position'], 2019)
        self.assertTrue(report['torque_restored_verified'])
        self.assertFalse(report['torque_off_verified'])
        self.assertEqual(bus.writes[-1], ('Torque_Enable', 1))
        self.assertEqual(bus.torque, 1)

    def test_six_count_settling_error_still_returns(self):
        # Physical report pan-20261229-154701: 2023 -> 2298 against 2304,
        # with Moving=0. Previously the four-count tolerance stopped the return.
        bus, report = Bus(), {}
        bus.position = bus.goal = 2023
        bus.torque = bus.other_torque = 1
        original_write = bus.write
        def lagged_write(name, motor, value, *, normalize):
            previous = bus.position
            original_write(name, motor, value, normalize=normalize)
            if name == "Goal_Position" and value != previous:
                bus.position = value - 6 if value > previous else value + 6
        with patch.object(bus, "write", side_effect=lagged_write):
            pan.execute(bus, report)
        self.assertEqual(report["outward_position"], 2298)
        self.assertLessEqual(abs(report["return_position"]-2023), 8)
        self.assertIn(("Goal_Position", 2023), bus.writes)
        self.assertTrue(report["torque_restored_verified"])

    def test_endpoint_requires_moving_flag_to_clear(self):
        bus, report = Bus(), {}
        original_read = bus.read
        def moving_read(name, motor, *, normalize):
            if name == "Moving":
                return 1
            return original_read(name, motor, normalize=normalize)
        with patch.object(bus, "read", side_effect=moving_read), self.assertRaises(TimeoutError):
            pan.execute(bus, report)
        self.assertNotIn("return_position", report)
        self.assertTrue(report["torque_restored_verified"])

    def test_stall_releases(self):
        bus, report = Bus(), {}
        bus.stall = True
        with self.assertRaises((TimeoutError,RuntimeError)):
            pan.execute(bus, report)
        self.assertTrue(report['torque_off_verified'])
        self.assertEqual(bus.torque, 0)

    def test_interrupt_releases(self):
        bus, report = Bus(), {}
        with patch('pan_sweep.time.sleep', side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
            pan.execute(bus, report)
        self.assertTrue(report['torque_off_verified'])
