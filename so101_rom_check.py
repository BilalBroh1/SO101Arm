"""SO-101 manual range check. Sends Feetech READ instructions only."""
import argparse
import csv
import json
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

JOINTS = dict(enumerate(("shoulder_pan", "shoulder_lift", "elbow_flex",
                         "wrist_flex", "wrist_roll", "gripper"), 1))
TORQUE, POSITION = 40, 56
CIRCLE = 4096


def read_register(bus, motor, address, size):
    request = bytes((motor, 4, 2, address, size))
    bus.reset_input_buffer()
    bus.write(b"\xff\xff" + request + bytes((~sum(request) & 255,)))
    raw = bus.read(size + 6)
    expected = bytes((255, 255, motor, size + 2))
    if len(raw) != size + 6 or raw[:4] != expected or sum(raw[2:]) & 255 != 255:
        raise RuntimeError(f"ID {motor}: missing or invalid servo reply for register {address}")
    if raw[4]:
        raise RuntimeError(f"ID {motor}: servo reported status 0x{raw[4]:02x}")
    return int.from_bytes(raw[5:-1], "little")


def require_off(bus, motors=JOINTS):
    for motor in motors:
        if read_register(bus, motor, TORQUE, 1) != 0:
            raise RuntimeError(f"Torque not off on {JOINTS[motor]}. Do not move by hand.")


def position(bus, motor):
    value = read_register(bus, motor, POSITION, 2)
    if not 0 <= value < CIRCLE:
        raise RuntimeError(f"{JOINTS[motor]}: unexpected encoder value {value}.")
    return value


def snapshot(bus):
    reads = {name: [] for name in JOINTS.values()}
    for _ in range(5):
        require_off(bus)
        for motor, name in JOINTS.items():
            reads[name].append(position(bus, motor))
        time.sleep(0.07)
    unstable = [name for name, values in reads.items() if max(values) - min(values) > 8]
    if unstable:
        raise RuntimeError("Pose not stable: " + ", ".join(unstable) + ". Support the arm and retry.")
    return {name: int(statistics.median(values)) for name, values in reads.items()}


def signed_delta(now, previous):
    return (now - previous + CIRCLE // 2) % CIRCLE - CIRCLE // 2


def scan(bus, motor, origin, stop):
    start = time.monotonic()
    require_off(bus, (motor,))
    previous = position(bus, motor)
    total = signed_delta(previous, origin)
    rows = [(0.0, previous, total)]
    while not stop():
        require_off(bus, (motor,))
        now = position(bus, motor)
        total += signed_delta(now, previous)
        previous = now
        elapsed = time.monotonic() - start
        rows.append((round(elapsed, 3), now, total))
        if elapsed >= 120:
            raise RuntimeError("Sweep ran for 120 seconds without Enter; restart the test.")
        time.sleep(0.05)
    require_off(bus)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--joint", default="all", choices=("all", *JOINTS.values()))
    args = parser.parse_args()
    try:
        import msvcrt
        import serial
    except ImportError as exc:
        print(f"Run on Windows in the same Python environment as LeRobot: {exc}", file=sys.stderr)
        return 1

    def enter_pressed():
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            if key == "\x03":
                raise KeyboardInterrupt
            if key == "\r":
                return True
        return False

    try:
        with serial.Serial(args.port, args.baud, timeout=0.18, write_timeout=0.25) as bus:
            time.sleep(0.15)
            require_off(bus)
            print("All six servos report torque OFF. No torque or motion commands are sent.")
            input("Support the arm in its resting pose, empty the gripper, then press Enter for zero: ")
            zeros = snapshot(bus)
            print("Zero pose (raw counts):", zeros)
            trace, result = [], {}
            for motor, name in JOINTS.items():
                if args.joint not in ("all", name):
                    continue
                require_off(bus)
                input(f"Return {name} to rest and press Enter to START its sweep: ")
                print("Move only this joint slowly through its comfortable range, both ways. "
                      "Stop before resistance or a collision. Return to rest and press Enter.")
                rows = scan(bus, motor, zeros[name], enter_pressed)
                low, high = min(rows, key=lambda r: r[2]), max(rows, key=lambda r: r[2])
                result[name] = {
                    "origin_raw": zeros[name], "low_raw": low[1], "high_raw": high[1],
                    "low_from_zero": low[2], "high_from_zero": high[2],
                    "span_counts": high[2] - low[2], "return_error_counts": rows[-1][2],
                    "samples": len(rows), "usable_sweep": len(rows) >= 10 and high[2] - low[2] >= 10,
                    "crossed_encoder_wrap": any(abs(a[1]-b[1]) > CIRCLE//2 for a,b in zip(rows, rows[1:])),
                }
                trace.extend((name, *row) for row in rows)
                print(f"{name}: {low[2]:+d} to {high[2]:+d} counts from zero; "
                      f"return {rows[-1][2]:+d}; {len(rows)} samples.")
                if not result[name]["usable_sweep"]:
                    print("Warning: Too little motion or too few samples; repeat this sweep.")
            final = snapshot(bus)
        folder = Path("outputs") / "rom"
        folder.mkdir(parents=True, exist_ok=True)
        stem = folder / datetime.now().strftime("so101-rom-%Y%m%d-%H%M%S-%f")
        report = {"mode": "read-only-manual-rom", "port": args.port, "baud": args.baud,
                  "zero_pose_raw": zeros, "final_pose_raw": final, "measured": result}
        stem.with_suffix(".json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        with stem.with_suffix(".csv").open("w", newline="", encoding="utf-8") as out:
            writer = csv.writer(out)
            writer.writerow(("joint", "seconds", "encoder_raw", "counts_from_zero"))
            writer.writerows(trace)
        print("Reports:", stem.with_suffix(".json"), "and", stem.with_suffix(".csv"))
        print("Observed ranges only. No calibration was changed.")
        return 0
    except KeyboardInterrupt:
        print("\nStopped. No motor settings changed.")
        return 130
    except (OSError, RuntimeError, EOFError) as exc:
        print(f"Stopped: {exc}", file=sys.stderr)
        print("Stop moving the arm and keep it supported. If it is powered unexpectedly, disconnect power.",
              file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
