"""Exercise the real Feetech SDK against six in-memory STS3215 register maps."""
from contextlib import redirect_stdout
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
            if data[40] and address == 42 and not self.stall:
                data[56:58] = value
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
        self.accept = True
        for mock in [patch("serial.Serial", return_value=self.bus),
                     patch("sys.stdin.isatty", return_value=True),
                     patch("builtins.input", side_effect=self.operator),
                     patch("sorter.arm.time.sleep")]:
            mock.start()
            self.addCleanup(mock.stop)

    def operator(self, prompt):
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
                         + [(6, 40, 0), (6, 48, 500)])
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
                self.assertEqual(self.bus.tx[-2:], [(6, 40, 0), (6, 48, 500)])
                self.assertTrue(self.bus.closed)

    def test_lost_release_ack_does_not_raise_torque_limit(self):
        self.bus.drop = (6, 40, 0)
        with self.assertRaisesRegex(ArmError, "TORQUE UNKNOWN"):
            self.execute()
        self.assertFalse(self.report["movement"]["torque_off_verified"])
        self.assertEqual(self.bus.tx[-3:], [(6, 40, 0)]*3)
