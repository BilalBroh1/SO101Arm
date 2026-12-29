"""Regression labels from visual review of the six original desktop captures."""
from collections import Counter
from pathlib import Path
import unittest
from zipfile import ZipFile

import cv2 as cv
import numpy as np

from sorter.geometry import OPENING_PX, WALL_BASE_PX
from sorter.grid import calibrate
from sorter.vision import detect


CAPTURES = Path(__file__).parent / "milestone1testset1"
PIECES = {"green cube", "red cube", "green triangle", "blue triangle", "green cylinder"}
TIPPED = {"green cylinder", "green triangle", "blue triangle"}
# Each entry identifies which pieces are resting on a side. The first board is empty.
SCENES = {
    "225421-196514": None,
    "225441-652950": set(),
    "225537-368420": {"green triangle"},
    "225612-420705": set(),
    "225623-144979": TIPPED,
    "225631-593423": TIPPED,
}


class TestCaptures(unittest.TestCase):
    def assert_box_alignment(self, board):
        # Compare the fixed annotation with edges in the unannotated image.
        edges = cv.Canny(cv.cvtColor(board, cv.COLOR_BGR2GRAY), 20, 50)
        distance = cv.distanceTransform(255 - edges, cv.DIST_L2, 5)
        for path in (np.vstack((OPENING_PX, OPENING_PX[0])), WALL_BASE_PX):
            for a, b in zip(path, path[1:]):
                x, y = np.rint(np.linspace(a, b, 50)).astype(int).T
                self.assertGreaterEqual(np.mean(distance[y, x] <= 3), 0.9, (a, b))

    def test_shape_pose_and_selection(self):
        for stamp, sideways in SCENES.items():
            path = CAPTURES / f"capture-20261228-{stamp}.zip"
            expected = Counter()
            if sideways is not None:
                expected.update((name, "side" if name in sideways else "upright") for name in PIECES)
            # Check both the original Windows rectification and a fresh calibration.
            with ZipFile(path) as archive:
                for source in ("board.png", "overhead.png"):
                    with self.subTest(capture=stamp, image=source):
                        frame = cv.imdecode(np.frombuffer(archive.read(source), np.uint8), cv.IMREAD_COLOR)
                        if source == "overhead.png":
                            grid = calibrate(frame)
                            self.assertIsNotNone(grid)
                            frame = grid.rectify(frame)
                        self.assert_box_alignment(frame)
                        items, _ = detect(frame)
                        actual = Counter((f"{i.color} {i.shape}", i.pose) for i in items)
                        self.assertEqual(actual, expected)
                        for item in items:
                            selected = item.pose == "upright"
                            self.assertEqual(item.matches("all", "all"), selected)
                            report = item.record(item.color, item.shape)
                            self.assertEqual(report["selected"], selected)
                            self.assertEqual(report["pose"], item.pose)
