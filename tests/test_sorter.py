import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

import cv2 as cv
import numpy as np

from sorter.grid import aligned, calibrate
from sorter.vision import detect

ROOT = Path(__file__).resolve().parents[1]
INK = {"green": (44, 125, 12), "red": (14, 27, 174), "blue": (95, 25, 6)}
PIECES = [
    ("red", "triangle", 100, 100, 18), ("blue", "cube", 250, 100, 39),
    ("green", "cylinder", 400, 100, 0), ("blue", "triangle", 110, 300, 57),
    ("green", "cube", 245, 300, 67), ("red", "cylinder", 395, 300, 0),
    ("green", "triangle", 110, 580, 93), ("red", "cube", 254, 590, 6),
    ("blue", "cylinder", 415, 595, 0),
]


def render(pieces=PIECES, width=1920, shift=0):
    # Independent camera fixture: shifted mount, some radial distortion,
    # shadows, occluded dots, object height and a different camera centre.
    board = np.float32([[550, 700], [0, 700], [0, 0], [550, 0]])
    corners = np.float32([[660, 80], [1380, 59], [1538, 1000], [611, 1058]])
    homography = cv.getPerspectiveTransform(board, corners)

    def project(points):
        xy = cv.perspectiveTransform(np.float32(points).reshape(1, -1, 2), homography)[0]
        r = (xy - [960, 540]) / 800
        return np.int32(np.round(xy - 18 * r * (r*r).sum(axis=1, keepdims=True) + [shift, 0]))

    frame = np.full((1080, 1920, 3), 20, np.uint8)
    cv.fillConvexPoly(frame, project(board*1.02-[5, 7]), (190, 195, 200))
    for x in range(0, 551, 50):
        for y in range(0, 701, 50):
            pt = tuple(project([[x, y]])[0])
            cv.circle(frame, pt, 3, (9, 8, 8), -1, cv.LINE_AA)
    cv.rectangle(frame, (990+shift, 220), (1170+shift, 390), (161, 165, 167), -1)
    cv.rectangle(frame, (1650, 450), (1704, 505), INK["red"], -1)
    for color, shape, x, y, angle in pieces:
        if shape == "cube":
            base = cv.boxPoints(((x, y), (35, 35), angle))
        else:
            n = 3 if shape == "triangle" else 48
            radius = 40/np.sqrt(3) if n == 3 else 17.5
            t = np.radians(angle-90) + np.arange(n)*2*np.pi/n
            base = [x, y] + radius*np.column_stack([np.cos(t), np.sin(t)])
        top = [320, -25] + (base-[320, -25])*880/845
        corners = cv.convexHull(project(np.vstack([base, top])))
        cv.fillConvexPoly(frame, corners+np.int32([35, 10]), (83, 81, 82))
        cv.fillConvexPoly(frame, corners, tuple(i*2//3 for i in INK[color]))
        cv.fillConvexPoly(frame, project(top), INK[color])
    return cv.resize(frame, (width, width*9//16), interpolation=cv.INTER_AREA)


class TestSorter(unittest.TestCase):
    def test_all_combinations(self):
        for width in (1920, 1280):
            with self.subTest(width=width):
                raw = render(width=width)
                grid = calibrate(raw)
                self.assertIsNotNone(grid)
                self.assertGreater(len(grid.pixels), 110)
                self.assertTrue(aligned(raw, grid))
                found, _ = detect(grid.rectify(raw))
                self.assertEqual(len(found), 9)
                for color, shape, x, y, angle in PIECES:
                    item = min(found, key=lambda i: np.hypot(i.x_mm-x, i.y_mm-y))
                    self.assertTrue(item.matches(color, shape), item.record(color, shape))
                    self.assertLess(np.hypot(item.x_mm-x, item.y_mm-y), 4)
                    if shape == "cylinder":
                        self.assertIsNone(item.angle_deg)
                    else:
                        period = 90 if shape == "cube" else 120
                        delta = (item.angle_deg-angle+period/2) % period - period/2
                        self.assertLessEqual(abs(delta), 6)
                self.assertEqual(sum(i.matches("red", "all") for i in found), 3)
                self.assertEqual(sum(i.matches("all", "cube") for i in found), 3)

    def test_box_arm_and_desk_excluded(self):
        raw = render([("red", "cube", 265, 460, 59), ("green", "cylinder", 505, 300, 0)])
        self.assertEqual(detect(calibrate(raw).rectify(raw))[0], [])

    def test_opening_and_visible_walls_excluded(self):
        board = np.full((701, 551, 3), 180, np.uint8)
        # Include the lower lip, which extends past the old footprint mask.
        rim = np.int32([[201, 458], [250, 430], [314, 532], [265, 558]])
        wall = np.int32([[213, 422], [256, 395], [315, 495], [314, 532], [250, 430]])
        cv.fillConvexPoly(board, rim, INK["blue"])
        cv.fillPoly(board, [wall], INK["red"])
        items, mask = detect(board)
        self.assertEqual(items, [])
        self.assertFalse(mask.any())

    def test_bad_grid_and_manual_recovery(self):
        raw = render([])
        grid = calibrate(raw)
        blank = np.zeros_like(raw)
        self.assertFalse(aligned(blank, grid))
        self.assertIsNone(calibrate(blank))
        moved = render([], shift=102)
        self.assertFalse(aligned(moved, grid))
        self.assertIsNone(calibrate(moved))
        seed = np.float32([[762, 80], [1482, 59], [1640, 1000], [713, 1058]]) / [1920, 1080]
        self.assertIsNotNone(calibrate(moved, seed))

    def test_reject_unrecognized_and_merged_regions(self):
        board = np.full((701, 551, 3), 185, np.uint8)
        cv.rectangle(board, (50, 130), (105, 154), INK["green"], -1)
        cv.rectangle(board, (105, 130), (115, 165), INK["green"], -1)
        items, _ = detect(board)
        self.assertTrue(items)
        self.assertFalse(any(i.matches("all", "all") for i in items))

    def test_cli_saves_valid_and_invalid_results(self):
        for valid in (True, False):
            with tempfile.TemporaryDirectory() as tmp:
                frame = render() if valid else np.zeros((720, 1280, 3), np.uint8)
                cv.imwrite(str(Path(tmp)/"input.png"), frame)
                result = subprocess.run([sys.executable, str(ROOT/"milestone01.py"), "--once",
                                         "--image", "input.png", "--shape", "cube", "--color", "blue"],
                                        cwd=tmp, capture_output=True, text=True)
                self.assertEqual(result.returncode, 0 if valid else 2, result.stderr)
                with ZipFile(next(Path(tmp).glob("outputs/*.zip"))) as z:
                    report = json.loads(z.read("report.json"))
                    self.assertEqual(report["grid_valid"], valid)
                    self.assertFalse(report["motion_enabled"])
                    self.assertEqual("fixed_box_estimate" in report, valid)
                    if valid:
                        box = report["fixed_box_estimate"]
                        self.assertFalse(box["motion_verified"])
                        self.assertEqual(box["height_mm"], 63.5)
                        np.testing.assert_allclose(box["center"], [263, 459], atol=1)
                        self.assertGreater(box["rectified_opening_center_px"][1] - box["center"][1], 30)
                    self.assertIn("overhead.png", z.namelist())
                    self.assertIn("dashboard.png", z.namelist())
                    self.assertEqual("annotated.png" in z.namelist(), valid)
                    selected = [i["shape"] for i in report["objects"] if i["selected"]]
                    self.assertEqual(selected, ["cube"] if valid else [])


if __name__ == "__main__":
    unittest.main()
