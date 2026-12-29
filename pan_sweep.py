"""Shoulder pan 24.7 degree outward sweep and return, in raw encoder counts."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import time

from check_lerobot import JOINTS, follower_bus, make_follower, read_follower

PAN = "shoulder_pan"
LOWER, UPPER = 1161, 2993
COUNTS = round(24.7 * 4096 / 360)
ENDPOINT_TOLERANCE = 8  # ~0.7 degrees; measured static error was six counts.


def read(bus, register):
    return int(bus.read(register, PAN, normalize=False))


def write(bus, register, value):
    bus.write(register, PAN, value, normalize=False)


def target_for(start, direction):
    target = start + direction * COUNTS
    if direction not in (-1, 1) or not LOWER <= start <= UPPER or not LOWER <= target <= UPPER:
        raise ValueError("Shoulder-pan sweep exceeds calibrated limits 1161..2993.")
    return target


def observe(bus, report, goal, start, target, cap, stage):
    row = {r: read(bus, r) for r in ("Present_Position", "Goal_Position", "Torque_Enable",
           "Torque_Limit", "Status", "Present_Voltage", "Present_Temperature", "Moving")}
    row.update(stage=stage, time=time.monotonic())
    report["samples"].append(row)
    flags = bus.sync_read("Torque_Enable", normalize=False)
    if set(flags) != set(JOINTS) or any(flags[j] != report["initial_torque"][j] for j in JOINTS if j != PAN):
        raise RuntimeError("Another joint's torque state changed.")
    if row["Status"] or not 48 <= row["Present_Voltage"] <= 60 or not 5 <= row["Present_Temperature"] < 50:
        raise RuntimeError("Servo fault, supply or temperature error.")
    pos = row["Present_Position"]
    if not LOWER <= pos <= UPPER or not min(start, target)-12 <= pos <= max(start, target)+12:
        raise RuntimeError("Shoulder-pan feedback outside sweep bounds.")
    if row["Goal_Position"] != goal or row["Torque_Limit"] != cap:
        raise RuntimeError("Goal or torque limit readback changed.")
    return row


def execute(bus, report, direction=1):
    start = read(bus, "Present_Position")
    target = target_for(start, direction)
    cap = read(bus, "Torque_Limit")
    if not 0 < cap <= 1000:
        raise ValueError("Invalid active torque limit.")
    flags = bus.sync_read("Torque_Enable", normalize=False)
    if set(flags) != set(JOINTS) or any(v not in (0, 1) for v in flags.values()):
        raise ValueError("Invalid initial torque state.")
    report.update(start=start, target=target, counts=COUNTS, direction=direction,
                  torque_limit=cap, samples=[], initial_torque=dict(flags),
                  torque_restored_verified=False)
    initial_pan_torque = flags[PAN]
    try:
        # Firmware can energize on a goal write. Preload the measured position.
        write(bus, "Goal_Position", start)
        row = observe(bus, report, start, start, target, cap, "preload")
        if abs(row["Present_Position"]-start) > 3:
            raise RuntimeError("Position changed during preload.")
        if not row["Torque_Enable"]:
            write(bus, "Torque_Enable", 1)
        current = start
        for stage, endpoint in (("outward", target), ("return", start)):
            while current != endpoint:
                current += max(-6, min(6, endpoint-current))
                write(bus, "Goal_Position", current)
                deadline = time.monotonic() + .65
                while True:
                    time.sleep(.06)
                    row = observe(bus, report, current, start, target, cap, stage)
                    if row["Torque_Enable"] != 1:
                        raise RuntimeError("Shoulder-pan torque dropped.")
                    error = abs(row["Present_Position"]-current)
                    if error > 24:
                        raise RuntimeError("Shoulder-pan tracking error exceeds 24 counts.")
                    endpoint_reached = current == endpoint
                    if error <= (ENDPOINT_TOLERANCE if endpoint_reached else 12) and (
                            not endpoint_reached or not row["Moving"]):
                        break
                    if time.monotonic() >= deadline:
                        raise TimeoutError("Shoulder pan did not reach its target.")
            report[stage+"_position"] = row["Present_Position"]
            time.sleep(.12)
    finally:
        for _ in range(3):
            try:
                write(bus, "Torque_Enable", initial_pan_torque)
                if read(bus, "Torque_Enable") == initial_pan_torque:
                    report["torque_restored_verified"] = True
                    report["torque_off_verified"] = initial_pan_torque == 0
                    break
            except (Exception, KeyboardInterrupt) as exc:
                report.setdefault("release_errors", []).append(str(exc))
        if not report["torque_restored_verified"]:
            raise RuntimeError("Initial torque state could not be restored.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--direction", type=int, choices=(-1, 1), default=1)
    args = parser.parse_args()
    report = dict(mode="pan-sweep", port=args.port, passed=False)
    folder = Path(__file__).resolve().parent / "outputs/arm"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime("pan-%Y%m%d-%H%M%S-%f.json")
    try:
        robot = make_follower(args.port, report)
        with follower_bus(robot) as bus:
            read_follower(robot, report, allow_enabled=True)
            start = read(bus, "Present_Position")
            target = target_for(start, args.direction)
            print(f"Shoulder pan {start} -> {target} -> {start} counts (~24.7 degrees).", flush=True)
            print("Preserving each joint's initial torque state. Powered joints remain powered on exit.",
                  flush=True)
            execute(bus, report, args.direction)
            report["passed"] = True
    except (Exception, KeyboardInterrupt) as exc:
        report["error"] = str(exc) or type(exc).__name__
        print("Stopped:", report["error"])
    finally:
        path.write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
        print("Report:", path)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
