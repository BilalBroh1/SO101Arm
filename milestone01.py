"""SO-101 camera-only sorting preview. No serial connection or motor commands."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import json
from pathlib import Path
import sys
import time
from zipfile import ZipFile, ZIP_DEFLATED

import cv2 as cv
import numpy as np

from sorter import display
from sorter.grid import SEED, aligned, calibrate
from sorter.geometry import CAMERA_HEIGHT, CAMERA_XY, box_estimate
from sorter.vision import COLORS, SHAPES, detect

WINDOW = "SO-101 | Sorting vision"
OUTPUT = Path("outputs")
ANCHORS = OUTPUT / "camera-corners.json"


def read_frame(camera):
    ok, frame = camera.read()
    if not ok or frame is None or frame.size == 0:
        raise RuntimeError("Camera stopped returning frames. Close other camera apps and reconnect.")
    return frame


def open_camera(stack, index, width, height):
    backend = cv.CAP_DSHOW if sys.platform == "win32" else cv.CAP_ANY
    camera = cv.VideoCapture(index, backend)
    stack.callback(camera.release)
    if not camera.isOpened():
        raise RuntimeError(f"Cannot open camera {index}. Check Windows camera permissions, "
                           "close other camera apps or change --camera / --wrist.")
    camera.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
    camera.set(cv.CAP_PROP_FRAME_WIDTH, width)
    camera.set(cv.CAP_PROP_FRAME_HEIGHT, height)
    camera.set(cv.CAP_PROP_FPS, 30)
    for _ in range(8):
        frame = read_frame(camera)
    print(f"Camera {index} streaming {frame.shape[1]} x {frame.shape[0]}")
    return camera


def save(frame, wrist, grid, board, mask, items, canvas, color, shape):
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    OUTPUT.mkdir(exist_ok=True)
    path = OUTPUT / f"capture-{stamp}.zip"
    report = dict(time_local=stamp, motion_enabled=False, grid_valid=grid is not None,
                  resolution=list(frame.shape[1::-1]), filter=dict(color=color, shape=shape),
                  objects=[item.record(color, shape) for item in items])
    images = {"overhead": frame, "wrist": wrist, "dashboard": canvas, "board": board, "mask": mask}
    if grid is not None:
        report.update(origin="wall-left grid dot, +X right, +Y towards operator",
                      units="mm", board_span=[550, 700], dot_spacing=50,
                      grid_fit_rms_mm=grid.error, grid_pixels=grid.pixels.tolist(),
                      grid_mm=grid.world.tolist(), assumed_camera_xy_mm=CAMERA_XY.tolist(),
                      assumed_camera_height_mm=CAMERA_HEIGHT, fixed_box_estimate=box_estimate())
        images["annotated"] = display.overlay(board, items, color, shape)
    with ZipFile(path, "x", compression=ZIP_DEFLATED) as archive:
        archive.writestr("report.json", json.dumps(report, indent=2, allow_nan=False))
        for name, img in images.items():
            if img is not None:
                ok, data = cv.imencode(".png", img)
                if not ok:
                    raise RuntimeError(f"Failed to encode {name}")
                archive.writestr(f"{name}.png", data.tobytes())
    print(f"Saved {path.resolve()}", flush=True)
    return path


def cycle(value, options):
    choices = ("all",) + options
    return choices[(choices.index(value) + 1) % len(choices)]


def run(args, stack):
    color, shape = args.color, args.shape
    seed = SEED
    if not args.image and not args.reset_grid and ANCHORS.exists():
        seed = np.array(json.loads(ANCHORS.read_text()), dtype=float)
        if seed.shape != (4, 2) or not np.isfinite(seed).all():
            raise ValueError(f"Bad corners file. Remove {ANCHORS} and retry.")
    if args.image:
        frame = cv.imread(str(args.image))
        if frame is None:
            raise ValueError(f"Cannot read {args.image}")
    else:
        camera = open_camera(stack, args.camera, args.width, args.height)
    wrist_camera = None
    if args.wrist is not None:
        wrist_camera = open_camera(stack, args.wrist, 640, 480)
    clicks = []
    if not args.once:
        cv.namedWindow(WINDOW, cv.WINDOW_NORMAL | cv.WINDOW_KEEPRATIO)
        stack.callback(cv.destroyAllWindows)
        cv.resizeWindow(WINDOW, 1000, 705)

        def click(event, x, y, flags, param):
            if event == cv.EVENT_LBUTTONDOWN:
                clicks.append((x, y))

        cv.setMouseCallback(WINDOW, click)

    grid, points, wrist = None, None, None
    retry_at = saved_until = 0
    while True:
        if not args.image:
            frame = read_frame(camera)
        if wrist_camera is not None:
            wrist = read_frame(wrist_camera)
        now = time.monotonic()
        if grid is not None and not aligned(frame, grid):
            print("Grid alignment lost. Clearing positions.")
            grid, retry_at = None, 0
        if points is None and grid is None and now >= retry_at:
            grid = calibrate(frame, seed)
            retry_at = now + 1
            if grid is not None:
                print(f"Grid fitted using {len(grid.pixels)} dots, fit RMS {grid.error:.2f} mm")
            else:
                print("Grid unavailable. Press G and click outer corner dots in order.")

        items, board, mask = [], None, None
        if grid is None:
            canvas, area = display.camera_view(frame, points, wrist)
        else:
            board = grid.rectify(frame)
            items, mask = detect(board)
            status = "Saved to outputs/" if now < saved_until else f"Overhead   {frame.shape[1]} x {frame.shape[0]}"
            canvas = display.dashboard(frame, wrist, grid, board, items, color, shape, status)

        if args.once:
            save(frame, wrist, grid, board, mask, items, canvas, color, shape)
            for item in items:
                print(item.record(color, shape))
            return 0 if grid is not None else 2

        cv.imshow(WINDOW, canvas)
        key = cv.waitKey(30 if args.image else 1) & 255
        if cv.getWindowProperty(WINDOW, cv.WND_PROP_VISIBLE) < 1:
            return 0
        while clicks:
            x, y = clicks.pop(0)
            if points is not None:
                left, top, width, height = area
                if left <= x < left+width and top <= y < top+height:
                    points.append([(x-left)/width, (y-top)/height])
                    if len(points) == 4:
                        candidate = calibrate(frame, np.array(points))
                        if candidate is not None:
                            seed, grid = np.array(points), candidate
                            if not args.image:
                                OUTPUT.mkdir(exist_ok=True)
                                ANCHORS.write_text(json.dumps(points))
                            print("Corner selection verified.")
                        else:
                            print("Corner fit failed. Press G to retry.")
                        points = None
                        clicks.clear()
                        break
            else:
                x1, y1, x2, y2 = display.SAVE
                if x1 <= x <= x2 and y1 <= y <= y2:
                    key = ord("s")

        if key == 27 and points is not None:
            points, retry_at = None, 0
        elif key in (27, ord("q")):
            return 0
        elif key == ord("g"):
            points, grid = [], None
        elif key == ord("r"):
            points, grid, retry_at = None, None, 0
        elif key == ord("c"):
            color = cycle(color, COLORS)
        elif key == ord("f"):
            shape = cycle(shape, SHAPES)
        elif key == ord("s") and points is None and (grid is None or board is not None):
            save(frame, wrist, grid, board, mask, items, canvas, color, shape)
            saved_until = time.monotonic() + 3


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", type=Path, help="Use a raw overhead photo instead of a camera")
    parser.add_argument("--camera", type=int, default=0, help="Overhead camera index")
    parser.add_argument("--wrist", type=int, help="Optional second camera index, e.g. 1")
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--color", choices=("all",)+COLORS, default="all")
    parser.add_argument("--shape", choices=("all",)+SHAPES, default="all")
    parser.add_argument("--once", action="store_true", help="Save one capture and exit without a GUI")
    parser.add_argument("--reset-grid", action="store_true", help="Ignore saved corner clicks this run")
    args = parser.parse_args()
    if args.wrist is not None and (args.image or args.wrist == args.camera):
        parser.error("Use --wrist only with a different live overhead camera.")
    try:
        with ExitStack() as stack:
            return run(args, stack)
    except (cv.error, OSError, ValueError, RuntimeError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
