"""Check the SO-101 through LeRobot. Read-only unless a powered gripper test is selected."""
import argparse
from contextlib import contextmanager
from dataclasses import asdict
from datetime import datetime
from importlib.metadata import PackageNotFoundError, version
import json
from pathlib import Path
import sys


ROBOT_ID = "my_so101_follower"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
GRIPPER_REGISTERS = (
    "CW_Dead_Zone", "CCW_Dead_Zone", "Minimum_Startup_Force",
    "P_Coefficient", "I_Coefficient", "D_Coefficient", "Torque_Limit",
    "Present_Velocity", "Present_Load", "Present_Current",
)


def make_follower(port, report):
    try:
        report["lerobot"] = version("lerobot")
    except PackageNotFoundError:
        # The original desktop setup may load a source checkout directly.
        import lerobot
        report["lerobot"] = getattr(lerobot, "__version__", "source checkout")
    from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig

    print("LeRobot", report["lerobot"], report["mode"], "on", port)
    return SOFollower(SOFollowerRobotConfig(
        port=port, id=ROBOT_ID, cameras={}, disable_torque_on_disconnect=False))


@contextmanager
def follower_bus(robot):
    # Use only the bus. robot.connect() would also configure the motors.
    bus = robot.bus
    if set(bus.motors) != set(JOINTS):
        raise ValueError("Unexpected follower motor list")
    if set(robot.calibration) != set(JOINTS):
        raise ValueError("Active LeRobot calibration missing or incomplete. Leave it unchanged.")
    try:
        bus.connect()
        yield bus
    finally:
        if bus.is_connected:
            bus.disconnect(disable_torque=False)


def inspect_follower(robot, report, *, powered=False, compare=False):
    with follower_bus(robot):
        read_follower(robot, report)
        if powered:
            from lerobot_gripper import run_test
            run_test(robot, report, read_follower, compare=compare)


def read_follower(robot, report, *, allow_enabled=False):
    bus = robot.bus
    reference = report["reference"] = {k: asdict(v) for k, v in robot.calibration.items()}
    readings = report["readings"] = {}
    issues = report["issues"] = []
    for register in ("Torque_Enable", "Present_Position", "Present_Voltage",
                     "Present_Temperature", "Status", "Moving", "Operating_Mode"):
        values = bus.sync_read(register, normalize=False)
        readings[register] = {name: int(values[name]) for name in JOINTS}
    actual = report["live_calibration"] = {
        k: asdict(v) for k, v in bus.read_calibration().items()
    }
    for number, name in enumerate(JOINTS, 1):
        ref = reference[name]
        if ref["id"] != number or actual.get(name) != ref:
            issues.append(f"{name} calibration mismatch")
        position = readings["Present_Position"][name]
        if not 0 <= ref["range_min"] <= position <= ref["range_max"] <= 4095:
            issues.append(f"{name} outside position limits")
        for register in ("Torque_Enable", "Status", "Moving", "Operating_Mode"):
            if register == "Torque_Enable" and allow_enabled:
                if readings[register][name] not in (0, 1):
                    issues.append(f"{name} invalid torque state")
                continue
            if readings[register][name]:
                issues.append(f"{name} {register}={readings[register][name]}")
        if not 48 <= readings["Present_Voltage"][name] <= 60:
            issues.append(f"{name} outside test voltage range")
        if not 5 <= readings["Present_Temperature"][name] < 50:
            issues.append(f"{name} outside test temperature range")
    jaw = report["gripper_raw"] = {}
    for register in GRIPPER_REGISTERS:
        jaw[register] = int(bus.read(register, "gripper", normalize=False))
    if not 0 < jaw["Torque_Limit"] <= 1000:
        issues.append("Invalid gripper torque limit")
    print("Positions (counts)", readings["Present_Position"])
    print("Gripper registers (raw)", jaw)
    if issues:
        raise ValueError(", ".join(issues))


def print_opening(motion):
    rows = [row for row in motion.get("samples", []) if row["stage"] == "open"]
    if rows:
        print("Opening samples (raw units, ms measured at position read)")
        fields = ("elapsed_ms", "Present_Position", "Goal_Position", "Moving",
                  "Present_Velocity", "Present_Load", "Present_Current")
        print("       ms  position      goal    moving  velocity      load   current")
        for row in rows:
            print("".join(f"{row.get(key, '-'):>10}" for key in fields))
        if "Present_Position" in rows[-1]:
            position = rows[-1]["Present_Position"]
            print(f"Opening requested {motion['target'] - motion['start']:+d}, "
                  f"measured {position - motion['start']:+d}, "
                  f"goal minus last position {motion['target'] - position:+d} counts.")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port")
    tests = parser.add_mutually_exclusive_group()
    tests.add_argument("--test-gripper", action="store_true", help="One powered +8 count opening.")
    tests.add_argument("--compare-gripper", action="store_true",
                       help="One powered +16 count opening at an existing limit of 150.")
    args = parser.parse_args()
    powered = args.test_gripper or args.compare_gripper
    if powered and not args.port:
        parser.error("Specify the confirmed follower port explicitly with --port.")
    args.port = args.port or "COM3"
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder = Path(__file__).resolve().parent / "outputs" / "arm"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"arm-{stamp}.json"
    mode = "lerobot-gripper" if args.test_gripper else "lerobot-check"
    if args.compare_gripper:
        mode = "lerobot-gripper-compare"
    report = dict(mode=mode, time_local=stamp, port=args.port, robot_id=ROBOT_ID,
                  python=sys.version.split()[0], passed=False)
    with path.open("x", encoding="utf-8") as file:
        try:
            robot = make_follower(args.port, report)
            inspect_follower(robot, report, powered=powered, compare=args.compare_gripper)
            report["passed"] = True
            if powered:
                print("Small opening tracked.")
            else:
                print("Six motors responded. Calibration matched. Torque reported off.")
        except (Exception, KeyboardInterrupt) as exc:
            report["error"] = f"{type(exc).__name__}: {exc}"
            print("Check stopped.", report["error"])
        finally:
            motion = report.get("movement", {})
            if motion.get("torque_off_verified") is False:
                print("WARNING: keep clear and disconnect motor power immediately.")
            elif motion.get("torque_off_verified"):
                print("Gripper torque verified off.")
            json.dump(report, file, indent=2)
            print("Report", path)
            print_opening(motion)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
