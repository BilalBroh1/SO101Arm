"""SO-101 diagnostics. Default mode reads registers only."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys

from serial.tools import list_ports

from sorter.arm import (ArmError, CALIBRATION, EXCURSION, Follower, JOINTS, TRACE_STEP,
                        inspect, load_calibration, require_cold_start, require_ready, require_trace_limit)


def show(rows):
    print("Joint             Position   Limits       Offset   Volts  Temp   Torque")
    for name, row in rows.items():
        if "position" in row:
            limits = f"{row['range_min']}..{row['range_max']}"
            print(f"{name:<18}{row['position']:>5}    {limits:<13}{row['homing_offset']:>5}"
                  f"   {row['voltage']:>4.1f} V  {row['temperature']:>3} C   {row['torque']}")
        for issue in row["issues"]:
            print(f"  BLOCKED {name}: {issue}")


def confirm(prompt, phrase):
    if not sys.stdin.isatty() or input(f"{prompt}\nType {phrase} to proceed: ").strip() != phrase:
        raise ArmError("Cancelled. No movement command sent.")


def run(args, report):
    try:
        calibration = load_calibration(args.calibration)
        report["reference"] = calibration
    except (ValueError, OSError) as exc:
        print(f"Cannot use {args.calibration}: {exc}")
        report["calibration_error"] = "Missing or invalid calibration. Check --calibration."
        calibration = {}

    print(f"Reading IDs 1-6 on {args.port}. No torque changes during inspection.")
    trace = args.mode == "trace-gripper"
    with Follower(args.port, trace=trace) as bus:
        initial = inspect(bus, calibration)
        report["initial"] = initial
        show(initial)
        if args.mode in ("check", "init-gripper") and "settings" in initial["gripper"]:
            jaw = initial["gripper"]
            print("Gripper settings (raw registers):", json.dumps(jaw["settings"], indent=2))
            print(f"Stored goal: {jaw['goal']}   Active torque limit: {jaw['torque_limit']}")
        require_ready(initial)
        print("All six calibration records agree with the servos. All torque is off.")
        if args.mode == "check":
            return
        if args.mode == "init-gripper":
            require_cold_start(initial)
            confirm("POWERED STARTUP: ID 6 may energize briefly at the startup limit of 500.\n"
                    "Request the measured position and limit 150, then release. Motion is possible.\n"
                    "Leave the jaw alone. Support the arm, empty the jaws and keep everyone clear.\n"
                    "Have the motor power disconnect within reach. Press Enter to cancel.",
                    "INIT 6")
            report["movement"] = {}
            bus.initialize_gripper(calibration, initial, report["movement"])
            print("Measured goal and limit 150 verified. Stop here and share the report.")
            return
        if trace:
            require_trace_limit(initial["gripper"])
        if args.mode == "probe-gripper":
            confirm("ID 6 setup probe. Leave the jaw where it is. Torque may turn on.\n"
                    "Secure the arm, empty the jaws and keep fingers and cables clear.\n"
                    "Be ready to disconnect motor power immediately. No opening requested.",
                    "PROBE 6")
            report["movement"] = {}
            bus.test_gripper(calibration, initial, report["movement"], probe=True)
            print("Setup checks passed. No opening requested. Stop here and share the report.")
            return
        confirm("Keep the arm supported. Gently open the unpowered jaw a few degrees by hand.\n"
                "Do not force it. Release the jaw and move your hands clear.", "CHECK")
        opened = inspect(bus, calibration)
        report["manual_check"] = opened
        show(opened)
        require_ready(opened)
        for name in JOINTS:
            delta = opened[name]["position"] - initial[name]["position"]
            if name == "gripper":
                if not 20 <= delta <= 250:
                    raise ArmError(f"Expected gripper increase of 20-250 counts, got {delta}.")
            elif abs(delta) > 8:
                raise ArmError(f"{name} moved {delta} counts. Check support and servo IDs.")
        print("Manual opening verified on ID 6.")
        if args.mode == "verify-gripper":
            return
        if trace:
            require_trace_limit(opened["gripper"])
        goal_enables_torque = trace or args.mode == "test-gripper-auto"
        if goal_enables_torque:
            print("The first position command will power the gripper after you confirm.")
        travel = TRACE_STEP if trace else EXCURSION
        confirm(f"POWERED TEST: ID 6 only, open by {travel} counts (~{travel*360/4096:.1f} motor degrees).\n"
                "Check the arm is secured, jaws empty, fingers and cables clear.\n"
                "Be ready to disconnect motor power immediately. Ctrl+C requests a stop.",
                "TRACE 6" if trace else "OPEN 6")
        report["movement"] = {}
        bus.test_gripper(calibration, opened, report["movement"],
                         goal_enables_torque=goal_enables_torque)
        print("Opening tracked. No return command.")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("mode", nargs="?", default="check",
                        choices=("ports", "check", "verify-gripper", "probe-gripper",
                                 "test-gripper", "test-gripper-auto", "trace-gripper", "init-gripper"),
                        help="Use test-gripper-auto or trace-gripper only if a probe showed "
                             "the goal write enables torque.")
    parser.add_argument("--port", help="Confirmed follower adapter (required for init-gripper)")
    parser.add_argument("--calibration", type=Path, default=CALIBRATION)
    args = parser.parse_args()
    if args.mode == "init-gripper" and not args.port:
        parser.error("Confirm the follower adapter with ports and specify --port for init-gripper.")
    if args.port is None:
        args.port = "COM3"
    if args.mode == "ports":
        ports = sorted(list_ports.comports())
        for port in ports:
            print(f"{port.device}   {port.description}")
        if not ports:
            print("No serial ports detected.")
        return 0

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    report = dict(time_local=stamp, port=args.port, mode=args.mode, passed=False)
    folder = Path("outputs") / "arm"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"arm-{stamp}.json"
    with path.open("x", encoding="utf-8") as file:
        try:
            run(args, report)
            report["passed"] = True
        except (ArmError, OSError, KeyboardInterrupt, EOFError) as exc:
            report["error"] = str(exc) or type(exc).__name__
            print("Stopped:", report["error"])
        finally:
            movement = report.get("movement", {})
            if movement.get("torque_off_verified"):
                print("Gripper torque verified off. The tool leaves the torque limit as set.")
            elif movement.get("torque_off_verified") is False:
                print("WARNING: torque off unconfirmed. Keep clear and disconnect motor power.")
            json.dump(report, file, indent=2)
            print("Diagnostic report:", path.resolve())
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
