"""Read the SO-101 elbow, or make one operator-confirmed, bounded elbow-only move."""
import argparse
import json
from datetime import datetime
from pathlib import Path
import sys
import time

from check_lerobot import JOINTS, follower_bus, make_follower, read_follower

ELBOW = "elbow_flex"
START_MIN, START_MAX = 2980, 3060
STEP = -32
CAP = 350
TOL = 10


def read(bus, name):
    return int(bus.read(name, ELBOW, normalize=False))


def write(bus, name, value):
    bus.write(name, ELBOW, value, normalize=False)


def states(bus, name):
    return {j: int(v) for j, v in bus.sync_read(name, normalize=False).items()}


def validate_torque(bus):
    flags = states(bus, "Torque_Enable")
    if set(flags) != set(JOINTS) or any(flags[j] for j in JOINTS if j != ELBOW):
        raise RuntimeError("Another joint is enabled or torque is unverified. Cut power.")
    return flags[ELBOW]


def observe(bus, report, stage, goal, origin, start):
    began = time.monotonic()
    row = {field: read(bus, field) for field in
           ("Present_Position", "Goal_Position", "Torque_Limit", "Status", "Moving",
            "Present_Voltage", "Present_Temperature", "Present_Load", "Present_Current")}
    row.update(stage=stage, t=round(time.monotonic() - start, 3),
               Torque_Enable=validate_torque(bus))
    report["samples"].append(row)
    if (time.monotonic() - began > .25 or row["Status"] or
            not 48 <= row["Present_Voltage"] <= 60 or not 5 <= row["Present_Temperature"] < 50):
        raise RuntimeError("Elbow fault or abnormal/late feedback.")
    pos = row["Present_Position"]
    if (row["Goal_Position"] != goal or row["Torque_Limit"] != report["cap"] or
            not min(origin, goal) - 8 <= pos <= max(origin, goal) + 8):
        raise RuntimeError("Elbow goal, cap, or travel was outside the test bounds.")
    return row


def run(bus, report, origin, cap):
    goal = origin + STEP
    report.update(origin=origin, goal=goal, cap=cap, samples=[], torque_off_verified=False)
    start = time.monotonic()
    try:
        if validate_torque(bus) or abs(read(bus, "Present_Position") - origin) > 2:
            raise RuntimeError("Elbow moved or torque changed before preload.")
        # This firmware can energize on a goal write. Preload only its live position,
        # with the existing limit already verified. No other motor is written.
        write(bus, "Goal_Position", origin)
        row = observe(bus, report, "preload", origin, origin, start)
        if abs(row["Present_Position"] - origin) > 3 or row["Moving"]:
            raise RuntimeError("Elbow moved during current-position preload.")
        if not row["Torque_Enable"]:
            write(bus, "Torque_Enable", 1)
        time.sleep(.06)
        row = observe(bus, report, "hold", origin, origin, start)
        if row["Torque_Enable"] != 1 or abs(row["Present_Position"] - origin) > 3 or row["Moving"]:
            raise RuntimeError("Elbow did not hold its starting position.")
        write(bus, "Goal_Position", goal)
        stop_at = time.monotonic() + .70
        while time.monotonic() < stop_at:
            time.sleep(.055)
            row = observe(bus, report, "extend", goal, origin, start)
            if row["Torque_Enable"] != 1:
                raise RuntimeError("Elbow torque dropped during the move.")
            if abs(row["Present_Position"] - goal) <= TOL and not row["Moving"]:
                return
        raise TimeoutError("Elbow did not settle within 10 counts of the target.")
    finally:
        for _ in range(3):
            try:
                write(bus, "Torque_Enable", 0)
                if validate_torque(bus) == 0:
                    report["torque_off_verified"] = True
                    break
            except (Exception, KeyboardInterrupt) as exc:
                report.setdefault("release_errors", []).append(str(exc))
        if not report["torque_off_verified"]:
            print("WARNING: Cut motor power now. Torque off could not be verified.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--move", action="store_true", help="Allow one motion after typing RUN ELBOW.")
    args = parser.parse_args()
    report = {"mode": "elbow-only" if args.move else "elbow-read-only", "port": args.port, "passed": False}
    folder = Path(__file__).resolve().parent / "outputs" / "arm"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime("elbow-%Y%m%d-%H%M%S-%f.json")
    try:
        robot = make_follower(args.port, report)
        with follower_bus(robot) as bus:
            read_follower(robot, report)
            origin = report["readings"]["Present_Position"][ELBOW]
            print(f"Elbow position: {origin}. Test starting window: {START_MIN} to {START_MAX}.")
            if args.move:
                cap = read(bus, "Torque_Limit")
                limits = report["reference"][ELBOW]
                goal = origin + STEP
                if not START_MIN <= origin <= START_MAX:
                    raise ValueError("Elbow is not in the test window. No commands sent.")
                if not 0 < cap <= CAP:
                    raise ValueError(f"Existing torque cap {cap} is above 350 or invalid. No commands sent.")
                if not limits["range_min"] + 64 <= goal <= limits["range_max"] - 64:
                    raise ValueError("Goal too close to a calibrated limit. No commands sent.")
                print(f"One elbow-only move from {origin} to {goal}, then torque OFF. No powered return.")
                print("Support the arm on a stable fixture, not by hand. Leave space to move and sag.")
                print("Keep hands and cables clear; have the physical power cutoff in reach.")
                if not sys.stdin.isatty() or input("Type RUN ELBOW to proceed, or Enter to cancel: ") != "RUN ELBOW":
                    raise ValueError("Cancelled. No commands sent.")
                fresh = {}
                read_follower(robot, fresh)
                if (fresh["reference"] != report["reference"] or
                        any(abs(p - report["readings"]["Present_Position"][j]) > 3
                            for j, p in fresh["readings"]["Present_Position"].items()) or
                        read(bus, "Torque_Limit") != cap):
                    raise ValueError("Pose, calibration or cap changed. No commands sent.")
                run(bus, report, origin, cap)
                if not report["torque_off_verified"]:
                    raise RuntimeError("Torque off could not be verified.")
            report["passed"] = True
    except (Exception, KeyboardInterrupt) as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        print("Stopped:", report["error"])
    finally:
        path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print("Report:", path)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
