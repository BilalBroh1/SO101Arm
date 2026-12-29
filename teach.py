"""Record an empty, hand-guided SO-101 route or review saved data offline."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import time

from check_lerobot import JOINTS, ROBOT_ID, follower_bus, make_follower, read_follower

OUTPUTS = Path(__file__).resolve().parent / "outputs"
RATE = 20
MAX_SECONDS = 90


def last_comparison(folder):
    """Read the existing +16 report. Cleanup is separate from the failed sample."""
    for path in sorted(folder.glob("arm-*.json"), reverse=True):
        try:
            data = json.loads(path.read_text(encoding="utf-8-sig"))
        except (ValueError, OSError):
            continue
        if not isinstance(data, dict) or data.get("mode") != "lerobot-gripper-compare":
            continue
        print("Previous comparison from", path.name)
        motion = data.get("movement", {})
        rows = motion.get("samples", [])
        if rows:
            row = rows[-1]
            stage = row["stage"]
            expected = {
                "preflight": (0, motion.get("previous_goal")),
                "hold": (1, motion.get("start")),
                "open": (1, motion.get("target")),
            }
            print("Last sample before cleanup =", stage)
            if stage in expected:
                torque, goal = expected[stage]
                for key, want in (("Torque_Enable", torque), ("Torque_Limit", 150),
                                  ("Goal_Position", goal)):
                    got = row.get(key)
                    print(f"  {key}  read {got}  expected {want}",
                          "<-- mismatch" if got is not None and got != want else "")
            print("Opening sample recorded =", any(s["stage"] == "open" for s in rows))
        print("Torque off verified during cleanup =", motion.get("torque_off_verified"))
        if "error" in data:
            print(data["error"])
        return
    print("No saved LeRobot comparison found in", folder)


def read_pose(bus, reference):
    for register in ("Torque_Enable", "Status"):
        values = bus.sync_read(register, normalize=False)
        for name in JOINTS:
            if values[name] != 0:
                raise RuntimeError(f"{name} {register}={values[name]}. Stop guiding the arm.")
    values = bus.sync_read("Present_Position", normalize=False)
    pose = {name: int(values[name]) for name in JOINTS}
    for name, value in pose.items():
        ref = reference[name]
        if not ref["range_min"] <= value <= ref["range_max"]:
            raise ValueError(f"{name} outside calibrated range at {value}. Stop guiding the arm.")
    return pose


def enter_pressed():
    if sys.platform == "win32":
        import msvcrt
        return msvcrt.kbhit() and msvcrt.getwch() in ("\r", "\n")
    import select
    if select.select([sys.stdin], [], [], 0)[0]:
        input()
        return True
    return False


def record(robot, data):
    with follower_bus(robot) as bus:
        read_follower(robot, data)
        print("Leave the arm supported and still. Do not guide it until RECORDING appears.")
        input("Press Enter to start the empty route. Ctrl+C cancels. ")
        pose = read_pose(bus, data["reference"])
        start = time.monotonic()
        rows = data["samples"]
        rows.append(dict(t=0.0, **pose))
        print("RECORDING - torque reported off. Wait 2 s, then guide with full support.")
        print("Pause 2 s above a pickup dot, then 2 s clear above the box. Keep jaws empty.")
        print("Return to supported rest, pause 2 s and press Enter to finish (90 s maximum).")
        due = start
        while True:
            due += 1 / RATE
            time.sleep(max(0, due - time.monotonic()))
            pose = read_pose(bus, data["reference"])
            now = time.monotonic()
            if now - start >= MAX_SECONDS:
                raise TimeoutError("Recording timed out. Support the arm and return to rest.")
            rows.append(dict(t=round(now - start, 6), **pose))
            if enter_pressed():
                return
            if now - due >= 1 / RATE:
                due = now  # Skip missed intervals instead of taking a burst of readings.


def pauses(rows):
    """Find approximate stationary arm poses. The jaw may move during a pause."""
    first = 0
    for i in range(1, len(rows)):
        row = rows[i]
        if (row["t"] - rows[i - 1]["t"] > 0.15 or
                any(abs(row[j] - rows[first][j]) > 12 for j in JOINTS[:-1])):
            if rows[i - 1]["t"] - rows[first]["t"] >= 1.0:
                yield first, i - 1
            first = i
    if rows[-1]["t"] - rows[first]["t"] >= 1.0:
        yield first, len(rows) - 1


def review(data):
    rows = data["samples"]
    if len(rows) < 2:
        raise ValueError("Too few samples to review.")
    gaps = [b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
    if not all(0 < gap < float("inf") for gap in gaps):
        raise ValueError("Invalid sample timing.")
    spans = {}
    for name in JOINTS:
        values = [r[name] for r in rows]
        spans[name] = max(values) - min(values)
    holds = list(pauses(rows))
    notes = []
    if max(gaps) > 0.15:
        notes.append("Timing gap over 150 ms.")
    if max(spans[j] for j in JOINTS[:-1]) < 30:
        notes.append("Little or no arm movement recorded.")
    if not holds or holds[0][0] != 0 or holds[-1][1] != len(rows) - 1:
        notes.append("Missing a stable start or finish.")
    if sum(a > 0 and b < len(rows) - 1 for a, b in holds) < 2:
        notes.append("Fewer than two intermediate pauses detected.")
    print(f'{len(rows)} samples over {rows[-1]["t"]:.1f} s, longest gap {max(gaps)*1000:.0f} ms')
    print("Travel spans in encoder counts", spans)
    print("Arm pauses in seconds", [(round(rows[a]["t"], 1), round(rows[b]["t"], 1))
                                    for a, b in holds])
    for note in notes:
        print("Review needed -", note)
    print("Recording only. Pause locations and powered tracking are unverified.")
    return dict(spans=spans, longest_gap_s=round(max(gaps), 6), pause_indices=holds, notes=notes)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--last-check", action="store_true", help="Explain the last comparison offline.")
    modes.add_argument("--review", type=Path, help="Review a saved route JSON offline.")
    modes.add_argument("--port", help="Confirmed follower port for recording (default COM3).")
    args = parser.parse_args()
    if args.review:
        data = json.loads(args.review.read_text(encoding="utf-8-sig"))
        if data.get("mode") != "hand-guided" or not data.get("completed"):
            raise ValueError("Expected a completed hand-guided route.")
        review(data)
        return 0
    last_comparison(OUTPUTS / "arm")
    if args.last_check:
        return 0

    if not sys.stdin.isatty():
        raise ValueError("Use an interactive terminal for recording.")
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    path = OUTPUTS / "routes" / f"route-{stamp}.json"
    path.parent.mkdir(exist_ok=True, parents=True)
    data = dict(mode="hand-guided", time_local=stamp, port=args.port or "COM3",
                robot_id=ROBOT_ID, rate_hz=RATE, units="raw counts", samples=[], completed=False)
    print("Read-only. Close other controllers. Start at supported rest with empty jaws.")
    print("Keep fingers clear of joints and jaws. Stop at resistance. Never force a joint.")
    with path.open("x", encoding="utf-8") as file:
        try:
            robot = make_follower(data["port"], data)
            record(robot, data)
            data["review"] = review(data)
            data["completed"] = True
        except (Exception, KeyboardInterrupt) as exc:
            data["error"] = f"{type(exc).__name__}: {exc}"
            print("Stopped.", data["error"])
            print("Keep the arm supported. If unexpected torque or motion occurs, cut motor power.")
        finally:
            json.dump(data, file, indent=2)
            print("Route" if data["completed"] else "Incomplete report", path)
    return 0 if data["completed"] else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, TypeError) as exc:
        sys.exit(f"Stopped. {exc}")
