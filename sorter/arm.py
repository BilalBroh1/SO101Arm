"""SO-101 follower checks. All positions are raw STS3215 encoder counts."""
import json
import time
from pathlib import Path

import scservo_sdk as scs

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
GRIPPER_ID = 6
MODEL = 777
CALIBRATION = (Path.home() / ".cache/huggingface/lerobot/calibration/robots"
               / "so_follower/my_so101_follower.json")
# STS/SMS register addresses from LeRobot's motors/feetech/tables.py.
TORQUE, GOAL, LIMIT = 40, 42, 48
EXCURSION = 30
TRACE_STEP = 8
TEST_LIMIT = 150  # 15% command ceiling, not a measured force limit


class ArmError(RuntimeError):
    pass


def load_calibration(path):
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or set(data) != set(JOINTS):
        raise ValueError("Expected a six-joint SO-101 follower calibration")
    for motor, joint in enumerate(JOINTS, 1):
        row = data[joint]
        fields = ("id", "drive_mode", "homing_offset", "range_min", "range_max")
        if (not isinstance(row, dict) or any(type(row.get(k)) is not int for k in fields)
                or row["id"] != motor or row["drive_mode"] != 0
                or abs(row["homing_offset"]) > 2047
                or not 0 <= row["range_min"] < row["range_max"] <= 4095):
            raise ValueError(f"Invalid calibration or unexpected ID/direction for {joint}")
    return data


class _Port(scs.PortHandler):
    # Match LeRobot's extra USB latency allowance and avoid wall-clock jumps.
    def getCurrentTime(self):
        return time.monotonic() * 1000

    def setPacketTimeout(self, packet_length):
        self.setPacketTimeoutMillis(50 + (packet_length + 3) * self.tx_time_per_byte)


class Follower:
    def __init__(self, port, *, trace=False):
        self.port = _Port(port)
        self.packet = scs.PacketHandler(0)
        self.trace = trace

    def __enter__(self):
        if not self.port.setBaudRate(1_000_000):
            raise ArmError("Cannot open the adapter at 1 Mbps")
        try:
            self.port.ser.write_timeout = 0.2
        except OSError:
            self.port.closePort()
            raise
        return self

    def __exit__(self, *args):
        self.port.closePort()

    def _check(self, motor, address, result, error):
        if result != scs.COMM_SUCCESS:
            self.port.is_using = False
            raise ArmError(f"ID {motor} register {address}: {self.packet.getTxRxResult(result)}")
        if error:
            raise ArmError(f"ID {motor} register {address}: servo error {error:#x} "
                           f"{self.packet.getRxPacketError(error)}")

    def _read(self, motor, address, count):
        data, result, error = self.packet.readTxRx(self.port, motor, address, count)
        self._check(motor, address, result, error)
        if len(data) != count:
            raise ArmError(f"ID {motor}: incomplete register read")
        return bytes(data)

    def sample(self, motor):
        # Read model through mode, then volatile registers through moving.
        cfg = self._read(motor, 3, 31)
        # In trace mode verify the longer read works before any powered write.
        trace_jaw = self.trace and motor == GRIPPER_ID
        state = self._read(motor, TORQUE, 31 if trace_jaw else 27)
        offset = int.from_bytes(cfg[28:30], 'little')
        if offset > 4095:
            raise ArmError(f"ID {motor}: malformed homing offset")
        row = dict(model=int.from_bytes(cfg[:2], 'little'), id=cfg[2],
                    range_min=int.from_bytes(cfg[6:8], 'little'),
                    range_max=int.from_bytes(cfg[8:10], 'little'),
                    homing_offset=-(offset & 2047) if offset & 2048 else offset,
                    mode=cfg[30], torque=state[0], goal=int.from_bytes(state[2:4], 'little'),
                    torque_limit=int.from_bytes(state[8:10], 'little'),
                    position=int.from_bytes(state[16:18], 'little'),
                    voltage=state[22]/10, temperature=state[23], status=state[25], moving=state[26])
        if motor == GRIPPER_ID:
            # Reuse the two reads above. STS/SMS addresses are relative to
            # register 3 for cfg and register 40 for state.
            row["settings"] = {
                "max_torque_limit": int.from_bytes(cfg[13:15], "little"),
                "p": cfg[18], "d": cfg[19], "i": cfg[20],
                "minimum_startup_force_raw": int.from_bytes(cfg[21:23], "little"),
                "cw_dead_zone": cfg[23], "ccw_dead_zone": cfg[24],
                "acceleration_raw": state[1],
                "goal_time_raw": int.from_bytes(state[4:6], "little"),
                "goal_velocity_raw": int.from_bytes(state[6:8], "little"),
            }
        if trace_jaw:
            # STS/SMS registers 58, 60 and 69. Preserve raw direction bits.
            row.update(velocity_raw=int.from_bytes(state[18:20], "little"),
                       load_raw=int.from_bytes(state[20:22], "little"),
                       current_raw=int.from_bytes(state[29:31], "little"))
        return row

    def _write_gripper(self, register, value):
        # Only volatile gripper registers. Never address a body joint or broadcast.
        width = {TORQUE: 1, GOAL: 2, LIMIT: 2}[register]
        payload = list(value.to_bytes(width, "little"))
        result, error = self.packet.writeTxRx(self.port, GRIPPER_ID, register, width, payload)
        self._check(GRIPPER_ID, register, result, error)

    def _release(self, report):
        # A missing acknowledgement does not mean a torque command failed.
        for _ in range(3):
            try:
                self.port.is_using = False
                self._write_gripper(TORQUE, 0)
                if self._read(GRIPPER_ID, TORQUE, 1) == b'\x00':
                    report["torque_off_verified"] = True
                    return
            except (ArmError, OSError):
                continue
        raise ArmError("GRIPPER TORQUE UNKNOWN. Keep clear and disconnect servo power.")

    def initialize_gripper(self, calibration, baseline, report):
        """One powered, no-travel request for this follower's cold boot state."""
        require_cold_start(baseline)
        fresh = inspect(self, calibration)
        report["preflight"] = fresh
        require_cold_start(fresh)
        for joint in JOINTS:
            if abs(fresh[joint]["position"] - baseline[joint]["position"]) > 3:
                raise ArmError(f"{joint} shifted during confirmation. No writes sent.")

        # Re-sample ID 6 last, after a short stationary interval. Never use the
        # stored goal (zero) or a position recorded before the operator prompt.
        time.sleep(0.12)
        jaw = self.sample(GRIPPER_ID)
        report["before_write"] = jaw
        issues = check_state(jaw, GRIPPER_ID, calibration["gripper"])
        if issues:
            raise ArmError("Gripper changed. No writes sent. " + ", ".join(issues))
        start = jaw["position"]
        if (start != fresh["gripper"]["position"] or jaw["goal"] != 0
                or jaw["torque_limit"] != 500 or jaw["settings"] != fresh["gripper"]["settings"]):
            raise ArmError("Gripper position or startup settings changed. No writes sent.")

        # ID 6 RAM 42..49: present position as goal, unchanged zero time and
        # velocity, lower limit. Firmware timing is unknown. Treat the first
        # write as energizing at the original limit. Never retry this packet.
        payload = list(start.to_bytes(2, "little") + bytes(4) + TEST_LIMIT.to_bytes(2, "little"))
        report.update(stage="initialize", start=start, target=start, requested_limit=TEST_LIMIT,
                      torque_off_verified=False, samples=[])
        try:
            result, error = self.packet.writeTxRx(self.port, GRIPPER_ID, GOAL, len(payload), payload)
            self._check(GRIPPER_ID, GOAL, result, error)
        finally:
            self._release(report)

        # A lost or inconsistent post-check cannot count as successful setup.
        report["stage"] = "verify_initialization"
        try:
            for delay in (0, 0.12):
                if delay:
                    time.sleep(delay)
                self._verify_gripper(calibration, start, TEST_LIMIT, 0, 2, report)
                settings = report["samples"][-1]["settings"]
                if settings != jaw["settings"]:
                    raise ArmError("Unexpected change in gripper settings.")
        except (ArmError, OSError, KeyboardInterrupt):
            report["torque_off_verified"] = False
            self._release(report)
            raise

    def test_gripper(self, calibration, baseline, report, *, probe=False, goal_enables_torque=False):
        """Re-check after operator consent. Positive counts open the stock jaw."""
        if probe and goal_enables_torque:
            raise ArmError("A setup probe must stop on unexpected torque.")
        if self.trace and not goal_enables_torque:
            raise ArmError("Trace requires a confirmed goal-enabled gripper.")
        fresh = inspect(self, calibration)
        report["preflight"] = fresh
        require_ready(fresh)
        for joint in JOINTS:
            if abs(fresh[joint]["position"] - baseline[joint]["position"]) > 3:
                raise ArmError(f"{joint} changed after the prompt. Run the check again.")
        jaw = fresh["gripper"]
        start = jaw["position"]
        target = start if probe else start + EXCURSION
        if self.trace:
            require_trace_limit(jaw)
            target = start + TRACE_STEP
        limits = calibration["gripper"]
        if start < limits["range_min"] + 10 or target > limits["range_max"] - 15:
            raise ArmError("Gripper too close to an end stop. No movement command sent.")
        cap = min(jaw["torque_limit"], TEST_LIMIT)
        report.update(start=start, target=target, samples=[])
        # Either setup write could energize the motor. Never change the limit
        # with a stale target, even if the previous controller left a zero goal.
        if cap != jaw["torque_limit"] and abs(jaw["goal"] - start) > 2:
            raise ArmError(f"Stored goal {jaw['goal']} differs from position {start}. "
                           "No writes sent. Leave the jaw alone and share the report.")
        report["torque_off_verified"] = False
        try:
            if cap != jaw["torque_limit"]:
                report["stage"] = "set_limit"
                self._write_gripper(LIMIT, cap)
                self._verify_gripper(calibration, jaw["goal"], cap, 0, 2, report,
                                     expected_position=start)
            report["stage"] = "hold_current_position"
            self._write_gripper(GOAL, start)
            # This follower's probe showed that the goal write itself powers
            # the jaw. Only the explicitly selected test expects that behavior.
            self._verify_gripper(calibration, start, cap, int(goal_enables_torque), 2, report)
            if probe:
                return
            if goal_enables_torque:
                report["stage"] = "verify_hold"
                time.sleep(0.12)
            else:
                report["stage"] = "enable"
                self._write_gripper(TORQUE, 1)
            self._verify_gripper(calibration, start, cap, 1, 3, report)
            if self.trace:
                report["stage"] = "trace_open"
                self._write_gripper(GOAL, target)
                sent = time.monotonic()
                for delay in (0.04, 0.08, 0.12):
                    time.sleep(max(0, sent + delay - time.monotonic()))
                    # No second goal. Require actual progress at the final read.
                    tolerance = 3 if delay == 0.12 else TRACE_STEP
                    self._verify_gripper(calibration, target, cap, 1, tolerance, report,
                                         sent=sent)
                return
            report["stage"] = "open"
            for delta in range(5, EXCURSION+1, 5):
                self._write_gripper(GOAL, start+delta)
                time.sleep(0.12)
                self._verify_gripper(calibration, start+delta, cap, 1, 8, report)
        finally:
            # LIMIT itself is under investigation. Make torque-off the last
            # write, including on an exception or a lost acknowledgement.
            self._release(report)

    def _verify_gripper(self, calibration, goal, cap, torque, tolerance, report,
                        *, expected_position=None, sent=None):
        state = self.sample(GRIPPER_ID)
        state["stage"] = report["stage"]
        if sent is not None:
            state["elapsed_ms"] = round((time.monotonic() - sent) * 1000, 2)
        report["samples"].append(state)
        issues = check_state(state, GRIPPER_ID, calibration["gripper"], torque)
        if sent is not None and state["position"] > goal + 3:
            issues.append("gripper overshoot")
        if state["goal"] != goal or state["torque_limit"] != cap:
            issues.append("goal or torque limit readback differs")
        expected = goal if expected_position is None else expected_position
        if abs(state["position"] - expected) > tolerance:
            issues.append("gripper tracking error")
        if issues:
            raise ArmError(f"{report['stage']} (torque={state['torque']}): " + ", ".join(issues))


def require_cold_start(rows):
    require_ready(rows)
    jaw = rows["gripper"]
    settings = jaw["settings"]
    # Restrict this special case to the calibration and boot values observed
    # on the probed follower. Do not generalize it to other stale goals.
    if (jaw["range_min"], jaw["range_max"], jaw["homing_offset"]) != (1995, 3436, 731):
        raise ArmError("Unrecognized gripper calibration. No writes sent.")
    if not jaw["range_min"] + 10 <= jaw["position"] <= jaw["range_max"] - 15:
        raise ArmError("Gripper too close to an end stop. No writes sent.")
    if (jaw["goal"] != 0 or jaw["torque_limit"] != 500 or settings["max_torque_limit"] != 500
            or settings["goal_time_raw"] or settings["goal_velocity_raw"] or settings["acceleration_raw"]):
        raise ArmError("Expected a cold start with goal 0, limit 500 and zero motion settings. "
                       "No writes sent. Do not adjust the jaw or registers.")


def require_trace_limit(jaw):
    if not 0 < jaw["torque_limit"] <= TEST_LIMIT:
        raise ArmError(f"Trace requires an existing torque limit of 1..{TEST_LIMIT}, "
                       f"found {jaw['torque_limit']}. No writes sent. Share this report.")


def check_state(row, motor, expected, torque=0):
    issues = []
    if row["id"] != motor or row["model"] != MODEL:
        issues.append("unexpected servo ID or model")
    if row["mode"] != 0:
        issues.append("not in position mode")
    if row["torque"] != torque:
        issues.append(f"expected torque={torque}")
    if row["status"] or row["moving"]:
        issues.append("fault or moving")
    if not 4.8 <= row["voltage"] <= 6.0:
        issues.append("outside test supply range 4.8-6.0 V")
    if not 5 <= row["temperature"] < 50:
        issues.append("outside test temperature range 5-49 C")
    if not 0 <= row["range_min"] <= row["position"] <= row["range_max"] <= 4095:
        issues.append("position outside limits")
    if expected is None:
        issues.append("no valid calibration file")
    else:
        for key in ("id", "homing_offset", "range_min", "range_max"):
            if row[key] != expected[key]:
                issues.append(f"{key}={row[key]} (file {expected[key]})")
    return issues


def inspect(bus, calibration):
    rows = {}
    for motor, joint in enumerate(JOINTS, 1):
        try:
            row = bus.sample(motor)
        except (ArmError, OSError) as exc:
            rows[joint] = {"issues": [str(exc)]}
            continue
        row["issues"] = check_state(row, motor, calibration.get(joint))
        if motor == GRIPPER_ID and not 0 < row["torque_limit"] <= 1000:
            row["issues"].append("invalid gripper torque limit")
        rows[joint] = row
    return rows


def require_ready(rows):
    if any(row.get("torque") for row in rows.values()):
        raise ArmError("Torque already on. Keep clear, ensure the arm is supported "
                       "and disconnect motor power. No writes sent.")
    if any(rows[j]["issues"] for j in JOINTS):
        raise ArmError("Preflight blocked. Check the six servo readings and calibration.")
