"""Exercise the real Feetech SDK against six in-memory STS3215 register maps."""
from contextlib import chdir, redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import milestone02 as cli
from sorter.arm import ArmError, JOINTS


class SerialBus:
    def __init__(self):
        self.memory = {}
        self.tx = []
        self.reply = b""
        self.closed = False
        self.stall = False
        self.drop = None
        self.auto_enable_on = None
        for motor in range(1, 7):
            data = self.memory[motor] = bytearray(86)
            data[3:6] = bytes([9, 3, motor])  # 777, id
            data[9:13] = bytes([0, 4, 0, 12])  # 1024..3072
            data[31:33] = bytes([motor, 8])  # offset = -id
            data[48:50] = bytes([244, 1])  # limit 500
            data[56:58] = bytes([0, 8])  # position 2048
            data[62:64] = bytes([54, 26])

    def reset_input_buffer(self):
        self.reply = b""

    def flush(self):
        pass

    def close(self):
        self.closed = True

    def read(self, n):
        result, self.reply = self.reply[:n], self.reply[n:]
        return result

    def write(self, packet):
        assert packet[:2] == [255, 255] and (sum(packet[2:]) & 255) == 255
        motor, length, instruction, address = packet[2:6]
        assert length == len(packet)-4
        data = self.memory[motor]
        result = b""
        if instruction == 2:
            result = data[address:address+packet[6]]
        elif instruction == 3:
            value = bytes(packet[6:-1])
            self.tx.append((motor, address, int.from_bytes(value, "little")))
            data[address:address+len(value)] = value
            if address == self.auto_enable_on:
                data[40] = 1
            if data[40] and address == 42 and not self.stall:
                data[56:58] = value[:2]
            if self.tx[-1] == self.drop:
                return len(packet)
        else:
            raise AssertionError(f"Unexpected instruction {instruction}")
        body = bytes([motor, len(result)+2, 0]) + result
        self.reply = b"\xff\xff" + body + bytes([~sum(body) & 255])
        return len(packet)


class TestArm(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.bus = SerialBus()
        self.ref = Path(temp.name)/"calibration.json"
        self.ref.write_text(json.dumps({name: dict(id=i, drive_mode=0, homing_offset=-i,
                                                   range_min=1024, range_max=3072)
                                        for i, name in enumerate(JOINTS, 1)}))
        self.report = {}
        self.open_delta = 60
        # An earlier controller left a goal at the hand-opened position.
        self.bus.memory[6][42:44] = (2048 + self.open_delta).to_bytes(2, "little")
        self.accept = True
        for mock in [patch("serial.Serial", return_value=self.bus),
                     patch("sys.stdin.isatty", return_value=True),
                     patch("builtins.input", side_effect=self.operator),
                     patch("sorter.arm.time.sleep")]:
            mock.start()
            self.addCleanup(mock.stop)

    def operator(self, prompt):
        if "INIT 6" in prompt:
            return "INIT 6" if self.accept else ""
        if "TRACE 6" in prompt:
            return "TRACE 6" if self.accept else ""
        if "PROBE 6" in prompt:
            return "PROBE 6" if self.accept else ""
        if "CHECK" in prompt:
            pos = int.from_bytes(self.bus.memory[6][56:58], "little")
            self.bus.memory[6][56:58] = (pos+self.open_delta).to_bytes(2, "little")
            return "CHECK"
        return "OPEN 6" if self.accept else ""

    def execute(self, mode="test-gripper"):
        args = SimpleNamespace(mode=mode, port="fake", calibration=self.ref)
        with redirect_stdout(io.StringIO()):
            cli.run(args, self.report)

    def test_read_only(self):
        for mode in ("check", "verify-gripper"):
            self.execute(mode)
            self.assertEqual(self.bus.tx, [])
            self.assertTrue(self.bus.closed)
            self.assertEqual(self.report["initial"]["shoulder_lift"]["homing_offset"], -2)
            self.assertEqual(self.report["initial"]["wrist_roll"]["voltage"], 5.4)

    def test_check_reports_gripper_settings_from_existing_reads(self):
        jaw = self.bus.memory[6]
        jaw[16:18] = (500).to_bytes(2, "little")
        jaw[21:28] = bytes([16, 32, 2, 42, 1, 9, 11])
        jaw[41] = 12
        jaw[44:48] = bytes([3, 1, 5, 2])
        output = io.StringIO()
        argv = ["milestone02.py", "check", "--port", "fake", "--calibration", str(self.ref)]
        with chdir(self.ref.parent), redirect_stdout(output), patch("sys.argv", argv), \
                patch.object(self.bus, "write", wraps=self.bus.write) as send:
            self.assertEqual(cli.main(), 0)
        packets = [call.args[0][2:7] for call in send.call_args_list]
        self.assertEqual(packets, [[motor, 4, 2, address, size] for motor in range(1, 7)
                                   for address, size in [(3, 31), (40, 27)]])
        self.assertFalse(self.bus.tx)
        self.assertIn('"cw_dead_zone": 9', output.getvalue())
        path, = (self.ref.parent / "outputs/arm").glob("arm-*.json")
        initial = json.loads(path.read_text())["initial"]
        self.assertNotIn("settings", initial["wrist_roll"])
        self.assertEqual(initial["gripper"]["settings"], {
            "max_torque_limit": 500, "p": 16, "i": 2, "d": 32,
            "minimum_startup_force_raw": 298, "cw_dead_zone": 9, "ccw_dead_zone": 11,
            "acceleration_raw": 12, "goal_time_raw": 259, "goal_velocity_raw": 517,
        })

    def test_preflight_blocks_without_writes(self):
        for address, value in [(3, 8), (5, 4), (9, 5), (31, 7), (33, 1), (40, 1),
                               (57, 13), (62, 42), (63, 54), (65, 1), (66, 1)]:
            with self.subTest(address=address):
                data = self.bus.memory[2]
                previous, data[address] = data[address], value
                with self.assertRaises(ArmError):
                    self.execute()
                data[address] = previous
                self.assertEqual(self.bus.tx, [])
        self.ref.write_text("{}")
        with self.assertRaises(ArmError):
            self.execute()
        self.assertEqual(len(self.report["initial"]), 6)
        self.assertEqual(self.bus.tx, [])

    def test_wrong_direction_cancel_and_no_terminal(self):
        self.open_delta = -80
        with self.assertRaisesRegex(ArmError, "increase"):
            self.execute()
        self.open_delta = 60
        self.accept = False
        with self.assertRaisesRegex(ArmError, "Cancelled"):
            self.execute()
        with patch("sys.stdin.isatty", return_value=False), self.assertRaises(ArmError):
            self.execute()
        self.assertFalse(self.bus.tx)

    def test_end_stop_blocks_before_writes(self):
        self.bus.memory[6][56:58] = (2970).to_bytes(2, "little")
        with self.assertRaisesRegex(ArmError, "end stop"):
            self.execute()
        self.assertFalse(self.bus.tx)

    def test_success_writes_only_gripper_ram(self):
        self.execute()
        self.assertEqual(self.bus.tx, [(6, 48, 150), (6, 42, 2108), (6, 40, 1)]
                         + [(6, 42, 2108+i) for i in range(5, 31, 5)]
                         + [(6, 40, 0)])
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def prepare_trace(self):
        jaw = self.bus.memory[6]
        jaw[48:50] = (150).to_bytes(2, "little")
        jaw[58:62] = bytes([1, 128, 2, 4])
        jaw[69:71] = bytes([3, 1])
        self.bus.auto_enable_on = 42

    def prepare_boot(self):
        ref = json.loads(self.ref.read_text())
        ref["gripper"].update(range_min=1995, range_max=3436, homing_offset=731)
        self.ref.write_text(json.dumps(ref))
        jaw = self.bus.memory[6]
        for address, value in [(9, 1995), (11, 3436), (16, 500), (31, 731),
                               (42, 0), (48, 500), (56, 2055)]:
            jaw[address:address+2] = value.to_bytes(2, "little")
        self.bus.auto_enable_on = 42
        return jaw

    def test_init_one_combined_hold_then_release(self):
        jaw = self.prepare_boot()
        before = bytes(jaw)
        with patch.object(self.bus, "write", wraps=self.bus.write) as send:
            self.execute("init-gripper")
        packets = [call.args[0] for call in send.call_args_list]
        first = next(i for i, packet in enumerate(packets) if packet[4] == 3)
        self.assertEqual(packets[first][2:-1], [6, 11, 3, 42, 7, 8, 0, 0, 0, 0, 150, 0])
        self.assertEqual(packets[first+1][2:-1], [6, 4, 3, 40, 0])
        self.assertEqual(len(self.bus.tx), 2)
        self.assertEqual(jaw[:42], before[:42])
        self.assertEqual(jaw[50:], before[50:])
        movement = self.report["movement"]
        self.assertTrue(movement["torque_off_verified"])
        self.assertEqual(movement["start"], movement["target"])
        self.assertEqual(len(movement["samples"]), 2)
        for s in movement["samples"]:
            self.assertEqual((s["torque"], s["goal"], s["position"], s["torque_limit"]),
                             (0, 2055, 2055, 150))
        with self.assertRaisesRegex(ArmError, "cold start"):
            self.execute("init-gripper")
        self.assertEqual(len(self.bus.tx), 2)

    def test_init_requires_explicit_port(self):
        with patch("sys.argv", ["milestone02.py", "init-gripper"]), redirect_stderr(io.StringIO()), \
                self.assertRaises(SystemExit) as error:
            cli.main()
        self.assertEqual(error.exception.code, 2)
        self.assertFalse(self.bus.tx)

    def test_init_interrupt_on_write_releases(self):
        self.prepare_boot()
        write = self.bus.write

        def interrupt(packet):
            result = write(packet)
            if packet[4:6] == [3, 42]:
                raise KeyboardInterrupt
            return result

        with patch.object(self.bus, "write", side_effect=interrupt), self.assertRaises(KeyboardInterrupt):
            self.execute("init-gripper")
        self.assertEqual(self.bus.tx[-1], (6, 40, 0))
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_init_only_recognized_cold_start(self):
        with self.assertRaisesRegex(ArmError, "Unrecognized"):
            self.execute("init-gripper")
        jaw = self.prepare_boot()
        for address, value in [(42, 1), (41, 2), (44, 1), (46, 5), (16, 9), (48, 9),
                               (40, 1), (66, 1), (65, 1), (62, 47), (63, 50)]:
            with self.subTest(register=address):
                old, jaw[address] = jaw[address], value
                with self.assertRaises(ArmError):
                    self.execute("init-gripper")
                jaw[address] = old
        jaw[56:58] = (2000).to_bytes(2, "little")
        with self.assertRaisesRegex(ArmError, "end stop"):
            self.execute("init-gripper")
        self.assertFalse(self.bus.tx)

    def test_init_confirmation_and_drift(self):
        jaw = self.prepare_boot()
        with patch("builtins.input", return_value="OPEN 6"), self.assertRaisesRegex(ArmError, "Cancelled"):
            self.execute("init-gripper")
        def shifted(prompt):
            self.bus.memory[1][56] += 5
            return "INIT 6"
        with patch("builtins.input", side_effect=shifted), self.assertRaisesRegex(ArmError, "shifted"):
            self.execute("init-gripper")
        def drift(seconds):
            jaw[56] += 1
        with patch("sorter.arm.time.sleep", side_effect=drift), self.assertRaisesRegex(ArmError, "changed"):
            self.execute("init-gripper")
        self.assertFalse(self.bus.tx)

    def test_init_lost_ack_never_retries_hold(self):
        jaw = self.prepare_boot()
        self.bus.drop = (6, 42, 2055 + (150 << 48))
        with self.assertRaises(ArmError):
            self.execute("init-gripper")
        self.assertEqual(len(self.bus.tx), 2)
        self.assertEqual(self.bus.tx[-1], (6, 40, 0))
        self.assertEqual(jaw[40], 0)
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_init_lost_release_ack_reports_unknown(self):
        self.prepare_boot()
        self.bus.drop = (6, 40, 0)
        with self.assertRaisesRegex(ArmError, "TORQUE UNKNOWN"):
            self.execute("init-gripper")
        self.assertFalse(self.report["movement"]["torque_off_verified"])
        self.assertEqual(self.bus.tx[1:], [(6, 40, 0)] * 3)

    def test_init_fails_if_limit_ignored_or_torque_returns(self):
        jaw = self.prepare_boot()
        for address, value in [(48, 151), (40, 1), (56, 15)]:
            self.prepare_boot()
            def unexpected_change(seconds):
                if jaw[42]:
                    jaw[address] = value
            with patch("sorter.arm.time.sleep", side_effect=unexpected_change), self.assertRaises(ArmError):
                self.execute("init-gripper")
            self.assertEqual(self.bus.tx[-1], (6, 40, 0))
            self.assertEqual(jaw[40], 0)

    def test_trace_one_goal_and_release(self):
        self.prepare_trace()
        self.execute("trace-gripper")
        self.assertEqual(self.bus.tx, [(6, 42, 2108), (6, 42, 2116), (6, 40, 0)])
        movement = self.report["movement"]
        self.assertTrue(movement["torque_off_verified"])
        self.assertEqual(movement["target"], 2116)
        self.assertEqual(len(movement["samples"]), 5)
        for row in movement["samples"][2:]:
            self.assertEqual(row["stage"], "trace_open")
            self.assertIn("elapsed_ms", row)
            self.assertEqual((row["velocity_raw"], row["load_raw"], row["current_raw"]),
                             (32769, 1026, 259))

    def test_trace_no_motion_does_not_pass(self):
        self.prepare_trace()
        self.bus.stall = True
        with self.assertRaisesRegex(ArmError, "tracking error"):
            self.execute("trace-gripper")
        self.assertEqual(self.bus.tx, [(6, 42, 2108), (6, 42, 2116), (6, 40, 0)])
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_trace_blocks_high_limit_and_rechecks_after_consent(self):
        with self.assertRaisesRegex(ArmError, "found 500"):
            self.execute("trace-gripper")
        self.prepare_trace()
        def reset_limit(prompt):
            if "TRACE 6" in prompt:
                self.bus.memory[6][48:50] = (500).to_bytes(2, "little")
            return self.operator(prompt)
        with patch("builtins.input", side_effect=reset_limit), self.assertRaisesRegex(ArmError, "found 500"):
            self.execute("trace-gripper")
        self.assertFalse(self.bus.tx)

    def test_trace_needs_own_confirmation(self):
        self.prepare_trace()
        def wrong_confirmation(prompt):
            return self.operator(prompt) if "CHECK" in prompt else "OPEN 6"
        with patch("builtins.input", side_effect=wrong_confirmation):
            with self.assertRaisesRegex(ArmError, "Cancelled"):
                self.execute("trace-gripper")
        self.assertFalse(self.bus.tx)

    def test_trace_lost_step_ack_releases(self):
        self.prepare_trace()
        self.bus.drop = (6, 42, 2116)
        with self.assertRaises(ArmError):
            self.execute("trace-gripper")
        self.assertEqual(self.bus.tx[-1], (6, 40, 0))
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_goal_powered_opening_from_probed_position(self):
        # The probe left ID 6 at 2165 with torque off and the limit at 150.
        jaw = self.bus.memory[6]
        jaw[42:44] = jaw[56:58] = (2165).to_bytes(2, "little")
        jaw[48:50] = (150).to_bytes(2, "little")
        self.bus.auto_enable_on = 42
        self.execute("test-gripper-auto")
        movement = self.report["movement"]
        start = 2165 + self.open_delta
        self.assertEqual(self.bus.tx, [(6, 42, start+i) for i in range(0, 31, 5)]
                         + [(6, 40, 0)])
        self.assertEqual([s["stage"] for s in movement["samples"]],
                         ["hold_current_position", "verify_hold"] + ["open"] * 6)
        self.assertTrue(all(s["torque"] == 1 and s["torque_limit"] == 150
                            for s in movement["samples"]))
        self.assertEqual(movement["samples"][-1]["position"], start + 30)
        self.assertTrue(movement["torque_off_verified"])

    def test_goal_powered_mode_requires_exact_torque_transition(self):
        for trigger, stage in [(48, "set_limit"), (None, "hold_current_position")]:
            with self.subTest(trigger=trigger):
                bus = SerialBus()
                bus.auto_enable_on = trigger
                bus.memory[6][42:44] = (2108).to_bytes(2, "little")
                self.bus = bus
                with patch("serial.Serial", return_value=bus), self.assertRaisesRegex(ArmError, stage):
                    self.execute("test-gripper-auto")
                self.assertEqual(bus.tx, [(6, 48, 150)] + ([(6, 42, 2108)] if trigger is None else [])
                                 + [(6, 40, 0)])
                self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_goal_powered_hold_drift_prevents_opening(self):
        self.bus.auto_enable_on = 42
        def drift(_seconds):
            self.bus.memory[6][56:58] = (2112).to_bytes(2, "little")
        with patch("sorter.arm.time.sleep", side_effect=drift), self.assertRaisesRegex(ArmError, "verify_hold"):
            self.execute("test-gripper-auto")
        self.assertEqual(self.bus.tx, [(6, 48, 150), (6, 42, 2108), (6, 40, 0)])
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_goal_powered_lost_hold_ack_still_releases(self):
        self.bus.auto_enable_on = 42
        self.bus.drop = (6, 42, 2108)
        with self.assertRaises(ArmError):
            self.execute("test-gripper-auto")
        self.assertEqual(self.bus.tx, [(6, 48, 150), (6, 42, 2108), (6, 40, 0)])
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_probe_only_holds_then_releases(self):
        jaw = self.bus.memory[6]
        jaw[42:44] = (2049).to_bytes(2, "little")
        self.execute("probe-gripper")
        self.assertEqual(self.bus.tx, [(6, 48, 150), (6, 42, 2048), (6, 40, 0)])
        movement = self.report["movement"]
        self.assertEqual(movement["start"], movement["target"])
        self.assertEqual([s["stage"] for s in movement["samples"]],
                         ["set_limit", "hold_current_position"])
        self.assertTrue(movement["torque_off_verified"])

    def test_probe_cancel_stale_target_and_powered_jaw(self):
        jaw = self.bus.memory[6]
        self.accept = False
        with self.assertRaisesRegex(ArmError, "Cancelled"):
            self.execute("probe-gripper")
        self.accept = True
        jaw[42:44] = b"\x00\x00"
        for mode in ("probe-gripper", "test-gripper", "test-gripper-auto"):
            with self.assertRaisesRegex(ArmError, "Stored goal"):
                self.execute(mode)
        jaw[40] = 1
        with self.assertRaisesRegex(ArmError, "Torque already on"):
            self.execute("probe-gripper")
        self.assertFalse(self.bus.tx)

    def test_setup_auto_enable_stops_at_first_affected_write(self):
        for mode in ("probe-gripper", "test-gripper"):
            for register, stage in [(48, "set_limit"), (42, "hold_current_position")]:
                with self.subTest(mode=mode, register=register):
                    self.bus = SerialBus()
                    self.bus.auto_enable_on = register
                    jaw = self.bus.memory[6]
                    jaw[42:44] = (2165).to_bytes(2, "little")
                    jaw[56:58] = (2165 if mode == "probe-gripper" else 2105).to_bytes(2, "little")
                    with patch("serial.Serial", return_value=self.bus), self.assertRaisesRegex(ArmError, stage):
                        self.execute(mode)
                    writes = [(6, 48, 150)]
                    if register == 42:
                        writes.append((6, 42, 2165))
                    self.assertEqual(self.bus.tx, writes + [(6, 40, 0)])
                    movement = self.report["movement"]
                    self.assertEqual(movement["samples"][-1]["torque"], 1)
                    self.assertEqual(movement["samples"][-1]["stage"], stage)
                    self.assertTrue(movement["torque_off_verified"])
                    self.assertEqual(jaw[40], 0)

    def test_probe_respects_lower_limit_and_lost_goal_ack(self):
        self.bus.memory[6][48:50] = (100).to_bytes(2, "little")
        self.bus.auto_enable_on = 42
        self.bus.drop = (6, 42, 2048)
        with self.assertRaises(ArmError):
            self.execute("probe-gripper")
        self.assertEqual(self.bus.tx, [(6, 42, 2048), (6, 40, 0)])
        self.assertTrue(self.report["movement"]["torque_off_verified"])

    def test_stall_and_lost_enable_ack_release(self):
        for kind in ("stall", "lost_ack", "interrupt"):
            with self.subTest(kind=kind):
                self.bus.memory[6][56:58] = bytes([0, 8])
                self.bus.stall = kind == "stall"
                self.bus.drop = (6, 40, 1) if kind == "lost_ack" else None
                if kind == "interrupt":
                    with patch("sorter.arm.time.sleep", side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
                        self.execute()
                else:
                    with self.assertRaises(ArmError):
                        self.execute()
                self.assertEqual(self.bus.memory[6][40], 0)
                self.assertEqual(self.bus.tx[-1], (6, 40, 0))
                self.assertTrue(self.bus.closed)

    def test_lost_release_ack_does_not_raise_torque_limit(self):
        self.bus.drop = (6, 40, 0)
        with self.assertRaisesRegex(ArmError, "TORQUE UNKNOWN"):
            self.execute()
        self.assertFalse(self.report["movement"]["torque_off_verified"])
        self.assertEqual(self.bus.tx[-3:], [(6, 40, 0)]*3)
