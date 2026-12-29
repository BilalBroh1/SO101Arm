"""Preview the confirmed empty hover route. Only --trial permits a short powered departure and return."""
import argparse
from datetime import datetime
from hashlib import sha256
import json
from math import ceil
from pathlib import Path
import sys
import time

from check_lerobot import JOINTS, ROBOT_ID, follower_bus, make_follower, read_follower

OUTPUTS = Path(__file__).resolve().parent / "outputs"
ROUTE = OUTPUTS / "routes" / "route-20261229-142840-183736.json"
# Indices and bounds are specific to this operator-confirmed demonstration.
ROUTE_DIGEST = "c76d3d1ab17472b81f73b698294e2a834a73058d4701ba3df31abf608ccb44ad"
BODY = JOINTS[:-1]
CAP = 350
STEP = 6
INTERVAL = 0.05
START = 149
TURN = 162
PHASES = (
    ("approach dot", START, 281),
    ("dot hover and adjustment", 281, 357),
    ("transfer", 357, 392),
    ("box hover", 392, 457),
    ("return", 457, 511),
    ("settle at rest", 511, 547),
)


def load_route():
    data = json.loads(ROUTE.read_text(encoding="utf-8-sig"))
    if sha256(json.dumps(data, sort_keys=True).encode()).hexdigest() != ROUTE_DIGEST:
        raise ValueError("Expected the exact reviewed route from commit ddd0a52.")
    return data


def interpolate(a, b, ticks):
    for i in range(1, ticks + 1):
        yield {j: round(a[j] + (b[j] - a[j]) * i / ticks) for j in BODY}


def distance(a, b):
    return max(abs(a[j] - b[j]) for j in BODY)


def preview(data):
    """Offline only. Retain every measured pose, with no catch-up between long steps."""
    rows = data["samples"]
    print("Empty route preview. No motor commands or gripper actions.")
    plan = []
    for label, first, last in PHASES:
        n = 0
        for a, b in zip(rows[first:last], rows[first + 1:last + 1]):
            ticks = max(ceil(distance(a, b) / STEP), ceil((b["t"] - a["t"]) / INTERVAL))
            plan.extend(interpolate(a, b, ticks))
            n += ticks
        print(f'{label:28} recorded {rows[first]["t"]:5.2f}-{rows[last]["t"]:5.2f} s'
              f'   planned {n * INTERVAL:5.2f} s')
    print(f"Offline duration {len(plan) * INTERVAL:.2f} s. No full powered replay.")
    for j in BODY:
        ref = data["reference"][j]
        margin = min(min(p[j] - ref["range_min"], ref["range_max"] - p[j]) for p in plan)
        if margin < 30:
            print(f"Review {j} near limit ({margin} counts).")
    return plan


def trial_path(rows, live, reference):
    """Anchor only the first small shoulder/elbow displacement at the measured rest pose."""
    origin = {j: live[j] for j in BODY}
    if distance(live, rows[START]) > 36 or abs(live["gripper"] - rows[START]["gripper"]) > 20:
        raise ValueError("Rest pose differs from the teaching session. No automatic homing.")
    path = [origin]
    for sample in rows[START + 1:TURN + 1]:
        target = origin.copy()
        for j in ("shoulder_lift", "elbow_flex"):
            target[j] += sample[j] - rows[START][j]
        path.extend(interpolate(path[-1], target, max(1, ceil(distance(path[-1], target) / STEP))))
    path = [p for i, p in enumerate(path) if i == 0 or p != path[i - 1]]
    for pose in path:
        if distance(pose, origin) > 105:
            raise ValueError("Trial exceeds departure bound.")
        for j in BODY:
            ref = reference[j]
            if not ref["range_min"] + 24 <= pose[j] <= ref["range_max"] - 24:
                raise ValueError(f"Too close to {j} limit.")
    return path


def raw(bus, register):
    values = bus.sync_read(register, normalize=False)
    return {j: int(values[j]) for j in JOINTS}


def preflight(robot, data, report):
    bus = robot.bus
    read_follower(robot, report)
    if report["reference"] != data["reference"]:
        raise ValueError("Calibration changed since teaching.")
    limits = report["limits"] = raw(bus, "Torque_Limit")
    if any(not 0 < x <= 1000 for x in limits.values()):
        raise ValueError("Unexpected torque limit.")
    start = report["readings"]["Present_Position"]
    path = trial_path(data["samples"], start, data["reference"])
    if any(raw(bus, "Torque_Enable").values()) or any(raw(bus, "Moving").values()):
        raise ValueError("Arm must remain stationary with all torque off.")
    if any(abs(x - start[j]) > 2 for j, x in raw(bus, "Present_Position").items()):
        raise ValueError("Position changed during preflight.")
    return path


def release(bus, report):
    report["off_verified"] = False
    for _ in range(3):
        try:
            bus.sync_write("Torque_Enable", dict.fromkeys(BODY, 0), normalize=False)
            if not any(raw(bus, "Torque_Enable").values()):
                report["off_verified"] = True
                return
        except (Exception, KeyboardInterrupt) as exc:
            report.setdefault("release_errors", []).append(str(exc))
    raise RuntimeError("Torque off unconfirmed. Cut motor power immediately.")


def observe(bus, report, goal, stage, start, *, powered=True):
    before = time.monotonic()
    row = {"stage": stage, "goal": goal}
    report["samples"].append(row)
    for key in ("Present_Position", "Torque_Enable", "Goal_Position", "Torque_Limit",
                "Status", "Present_Voltage", "Present_Temperature", "Moving"):
        row[key] = raw(bus, key)
    row["t"] = round(time.monotonic() - start, 4)
    if time.monotonic() - before > 0.25:
        raise TimeoutError("Motor feedback too slow.")
    for j in JOINTS:
        if (row["Status"][j] or not 48 <= row["Present_Voltage"][j] <= 60
                or not 5 <= row["Present_Temperature"][j] < 50):
            raise RuntimeError(f"{j} fault, voltage or temperature outside range.")
        pos = row["Present_Position"][j]
        ref = report["reference"][j]
        if not ref["range_min"] + 10 <= pos <= ref["range_max"] - 10:
            raise RuntimeError(f"{j} near a calibrated limit.")
        if j == "gripper":
            if row["Torque_Enable"][j] or abs(pos - report["readings"]["Present_Position"][j]) > 8:
                raise RuntimeError("Unexpected gripper activity.")
            continue
        for key, expected in (("Goal_Position", goal[j]), ("Torque_Limit", report["caps"][j]),
                              ("Torque_Enable", int(powered))):
            if row[key][j] != expected:
                raise RuntimeError(f"{stage} {j} {key} read {row[key][j]}, expected {expected}.")
        if abs(pos - goal[j]) > (24 if powered else 3):
            raise RuntimeError(f"{stage} {j} position {pos}, goal {goal[j]}.")
    return distance(row["Present_Position"], goal), any(row["Moving"].values())


def execute(bus, path, report):
    """No online path input or full-route execution. Every goal gets feedback before advancing."""
    origin = path[0]
    report["caps"] = {j: min(CAP, report["limits"][j]) for j in BODY}
    report["samples"] = []
    start = time.monotonic()

    def deadline():
        if time.monotonic() - start > 12:
            raise TimeoutError("Trial time exceeded.")

    def follow(goal, stage, settle=False):
        deadline()
        bus.sync_write("Goal_Position", goal, normalize=False)
        since = time.monotonic()
        while True:
            time.sleep(INTERVAL)
            error, moving = observe(bus, report, goal, stage, start)
            deadline()
            if time.monotonic() - since > 0.65:
                raise TimeoutError(f"Tracking timeout at {stage}.")
            if error <= 12 and (not settle or not moving):
                return

    try:
        # A goal write can itself energize a servo. Never preload a stale recorded pose.
        bus.sync_write("Goal_Position", origin, normalize=False)
        release(bus, report)
        if distance(raw(bus, "Goal_Position"), origin) or distance(raw(bus, "Present_Position"), origin) > 3:
            raise RuntimeError("Current-position preload failed.")
        report["off_verified"] = False
        lowered = {j: x for j, x in report["caps"].items() if x < report["limits"][j]}
        if lowered:
            bus.sync_write("Torque_Limit", lowered, normalize=False)
        _, moving = observe(bus, report, origin, "preload", start, powered=False)
        if moving:
            raise RuntimeError("Movement during preload.")
        deadline()
        bus.sync_write("Torque_Enable", dict.fromkeys(BODY, 1), normalize=False)
        time.sleep(INTERVAL)
        error, moving = observe(bus, report, origin, "hold", start)
        if error > 12 or moving:
            raise RuntimeError("Unstable startup hold.")
        for goal in path[1:]:
            follow(goal, "out", goal == path[-1])
        report["turn"] = report["samples"][-1]["Present_Position"]
        for goal in reversed(path[:-1]):
            follow(goal, "back", goal == origin)
    finally:
        release(bus, report)


def run(robot, data, report, trial):
    with follower_bus(robot) as bus:
        path = preflight(robot, data, report)
        print("Proposed shoulder and elbow changes (counts)",
              {j: path[-1][j] - path[0][j] for j in ("shoulder_lift", "elbow_flex")})
        if not trial:
            print("Read-only start check complete. No commands sent.")
            return
        print("POWERED trial. Five arm joints, empty jaw, supported folded rest.")
        print("Clear hands and cables. Have a physical power cutoff ready.")
        print("Initial preload can energize at current limits", report["limits"])
        print("Motion limits reduced to at most 350/1000 and left reduced. Torque off can cause sag.")
        if not sys.stdin.isatty() or input("Type RUN SHORT to proceed, Enter cancels: ") != "RUN SHORT":
            raise ValueError("Cancelled before motor writes.")
        fresh = report["confirmed"] = {}
        again = preflight(robot, data, fresh)
        if (distance(path[0], again[0]) > 3 or fresh["limits"] != report["limits"] or
                abs(fresh["readings"]["Present_Position"]["gripper"] -
                    report["readings"]["Present_Position"]["gripper"]) > 3):
            raise ValueError("Arm or limits changed during confirmation.")
        execute(bus, again, fresh)
        for j in ("shoulder_lift", "elbow_flex"):
            excursion = fresh["turn"][j] - again[0][j]
            offset = fresh["samples"][-1]["Present_Position"][j] - again[0][j]
            print(f"{j} measured turn {excursion:+d}, return offset {offset:+d} counts")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--check", action="store_true", help="Read-only live start check.")
    modes.add_argument("--trial", action="store_true", help="Operator-confirmed short powered departure and return.")
    parser.add_argument("--port")
    args = parser.parse_args()
    if (args.check or args.trial) and not args.port:
        parser.error("Specify the confirmed port with --port.")
    data = load_route()
    preview(data)
    if not (args.check or args.trial):
        return 0
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    file = OUTPUTS / "routes" / f"trial-{stamp}.json"
    report = dict(mode="short-trial" if args.trial else "start-check", port=args.port,
                  robot_id=ROBOT_ID, route=ROUTE.name, passed=False)
    with file.open("x", encoding="utf-8") as stream:
        try:
            run(make_follower(args.port, report), data, report, args.trial)
            report["passed"] = True
        except (Exception, KeyboardInterrupt) as exc:
            report["error"] = f"{type(exc).__name__}: {exc}"
            print("Stopped.", report["error"])
        finally:
            result = report.get("confirmed", {})
            if result.get("off_verified") is False:
                print("WARNING - cut motor power immediately. Torque off unconfirmed.")
            elif result.get("off_verified"):
                print("Arm torque verified off.")
            json.dump(report, stream, indent=2)
            print("Report", file)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
