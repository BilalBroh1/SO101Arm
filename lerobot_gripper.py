"""One operator-confirmed SO-101 gripper trace using LeRobot's motor bus."""
import sys
import time

JAW = "gripper"
STEP = 8
COMPARISON_STEP = 16
LIMIT = 150
TOLERANCE = 3
OPEN_CHECKS_MS = (0, 60, 120, 180, 240, 300, 360)
OPEN_TIMEOUT = 0.42  # Software deadline. Serial I/O itself can still block.


def read(bus, name):
    return int(bus.read(name, JAW, normalize=False))


def release(bus, report):
    # Retry only torque-off. A lost response can still mean a write took effect.
    report["torque_off_verified"] = False
    for _ in range(3):
        try:
            bus.write("Torque_Enable", JAW, 0, normalize=False)
            if read(bus, "Torque_Enable") == 0:
                report["torque_off_verified"] = True
                return
        except (Exception, KeyboardInterrupt) as exc:
            report.setdefault("release_errors", []).append(str(exc))
    raise RuntimeError("Torque off unconfirmed. Keep clear and disconnect motor power.")


def sample(bus, report, goal, limit, torque, *, sent=None):
    row = {"stage": report["stage"]}
    report["samples"].append(row)
    for register in ("Present_Position", "Torque_Enable", "Torque_Limit", "Goal_Position"):
        row[register] = read(bus, register)
        if register == "Present_Position" and sent is not None:
            row["elapsed_ms"] = round(1000 * (time.monotonic() - sent), 2)
    if (row["Torque_Enable"], row["Torque_Limit"], row["Goal_Position"]) != (torque, limit, goal):
        raise RuntimeError("Gripper torque, limit or goal readback mismatch.")
    for register in ("Status", "Moving", "Present_Current", "Present_Load", "Present_Velocity",
                     "Present_Voltage", "Present_Temperature"):
        row[register] = read(bus, register)
    if (row["Status"] or not 48 <= row["Present_Voltage"] <= 60
            or not 5 <= row["Present_Temperature"] < 50):
        raise RuntimeError("Gripper fault, voltage or temperature outside test range.")
    if row["Moving"] and not (sent is not None and row["Moving"] == 1):
        raise RuntimeError("Gripper still moving.")
    position = row["Present_Position"]
    if sent is None and abs(position - report["start"]) > 2:
        raise RuntimeError("Gripper shifted during setup.")
    if sent is not None and not report["start"] <= position <= goal + TOLERANCE:
        raise RuntimeError("Gripper moved backwards or overshot.")
    return row


def observe_opening(bus, report, cap, sent):
    """Observe one command. Only allow extra time after measured progress."""
    goal = report["target"]
    peak = report["start"]
    previous_quiet = None
    unchanged = 0
    for ms in OPEN_CHECKS_MS:
        time.sleep(max(0, sent + ms / 1000 - time.monotonic()))
        if time.monotonic() - sent >= OPEN_TIMEOUT:
            break
        row = sample(bus, report, goal, cap, 1, sent=sent)
        if time.monotonic() - sent >= OPEN_TIMEOUT:
            break
        position = row["Present_Position"]
        if position < peak - 1:
            raise RuntimeError("Gripper reversed during opening.")
        unchanged = unchanged + 1 if position <= peak else 0
        peak = max(peak, position)
        within = abs(goal - position) <= TOLERANCE
        quiet = within and not row["Moving"] and row["Present_Velocity"] == 0
        if ms >= 120:
            if quiet and previous_quiet is not None and abs(position - previous_quiet) <= 1:
                return
            if not within and (peak == report["start"] or unchanged >= 2):
                raise RuntimeError(f"Opening stopped at {position}, expected {goal}. Do not increase torque.")
        previous_quiet = position if quiet else None
    raise RuntimeError(f"Opening did not settle near {goal} in time. Do not increase torque.")


def trace(bus, baseline, report, *, compare=False):
    jaw = baseline["reference"][JAW]
    if (jaw["id"], jaw["range_min"], jaw["range_max"], jaw["homing_offset"]) != (6, 1995, 3436, 731):
        raise ValueError("Unexpected gripper calibration.")
    start = baseline["readings"]["Present_Position"][JAW]
    step = COMPARISON_STEP if compare else STEP
    if not jaw["range_min"] + 10 <= start <= jaw["range_max"] - step - 15:
        raise ValueError("Gripper too close to an end stop.")
    limit = baseline["gripper_raw"]["Torque_Limit"]
    goal = read(bus, "Goal_Position")
    report.update(start=start, target=start + step, previous_goal=goal, samples=[], stage="preflight")
    if compare and limit != LIMIT:
        raise ValueError("Comparison requires the previous limit of 150. No writes sent.")
    if not 0 < limit <= 500:
        raise ValueError("Unexpected torque limit.")
    if limit > LIMIT and abs(goal - start) > 2:
        # Only the recognized boot state is eligible for a no-travel hold.
        if (goal != 0 or limit != 500 or read(bus, "Max_Torque_Limit") != 500
                or any(read(bus, k) for k in ("Acceleration", "Goal_Time", "Goal_Velocity"))):
            raise ValueError("Unexpected stored goal or startup settings. No writes sent.")
    time.sleep(0.12)
    sample(bus, report, goal, limit, 0)
    if read(bus, "Present_Position") != start:
        raise ValueError("Gripper position changed. No writes sent.")
    cap = min(limit, LIMIT)
    report["torque_off_verified"] = False
    try:
        if limit > cap and goal == 0:
            # Never apply a new limit against an out-of-range saved target.
            # A goal write can energize this particular servo immediately.
            report["stage"] = "cold_hold"
            bus.sync_write("Goal_Position", {JAW: start}, normalize=False)
            release(bus, report)
            goal = start
            sample(bus, report, goal, limit, 0)
        if limit > cap:
            report["stage"] = "reduce_limit"
            report["torque_off_verified"] = False
            bus.write("Torque_Limit", JAW, cap, normalize=False)
            sample(bus, report, goal, cap, 0)
        report["stage"] = "hold"
        report["torque_off_verified"] = False
        bus.sync_write("Goal_Position", {JAW: start}, normalize=False)
        sample(bus, report, start, cap, 1)
        time.sleep(0.12)
        sample(bus, report, start, cap, 1)
        report["stage"] = "open"
        target = report["target"]
        bus.sync_write("Goal_Position", {JAW: target}, normalize=False)
        observe_opening(bus, report, cap, time.monotonic())
    finally:
        release(bus, report)


def run_test(robot, report, inspect_follower, *, compare=False):
    if not sys.stdin.isatty():
        raise ValueError("Interactive confirmation required.")
    print("Powered ID 6 test. Support the arm, empty the jaw and keep hands and cables clear.")
    if compare:
        if report["gripper_raw"]["Torque_Limit"] != LIMIT:
            raise ValueError("Comparison requires the previous limit of 150. No writes sent.")
        print("One +16 count opening at the existing limit of 150. Be ready to cut motor power.")
        phrase = "OPEN 16"
    else:
        print("A startup hold may energize at the current limit (up to 500).")
        print("One +8 count opening at limit 150 or lower. Be ready to cut motor power.")
        phrase = "OPEN 6"
    if input(f"Type {phrase} to proceed or press Enter to cancel: ").strip() != phrase:
        raise ValueError("Cancelled. No writes sent.")
    fresh = report["preflight"] = {}
    inspect_follower(robot, fresh)
    for name, position in report["readings"]["Present_Position"].items():
        if abs(fresh["readings"]["Present_Position"][name] - position) > 3:
            raise ValueError(f"{name} shifted during confirmation. No writes sent.")
    if fresh["gripper_raw"]["Torque_Limit"] != report["gripper_raw"]["Torque_Limit"]:
        raise ValueError("Gripper limit changed during confirmation. No writes sent.")
    report["movement"] = {}
    trace(robot.bus, fresh, report["movement"], compare=compare)
