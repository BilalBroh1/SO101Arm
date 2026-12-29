"""Exercise live controls with camera and window I/O replaced by test doubles."""
from contextlib import ExitStack
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from zipfile import ZipFile

import cv2 as cv
import numpy as np

import milestone01 as app
from tests.test_sorter import render


class TestLive(unittest.TestCase):
    def setUp(self):
        resources = ExitStack()
        self.addCleanup(resources.close)
        self.temp = Path(resources.enter_context(tempfile.TemporaryDirectory()))
        resources.enter_context(patch.object(app, "OUTPUT", self.temp))
        resources.enter_context(patch.object(app, "ANCHORS", self.temp / "corners.json"))
        for name in ("namedWindow", "resizeWindow", "destroyAllWindows", "imshow",
                     "setMouseCallback", "getWindowProperty", "waitKey", "VideoCapture"):
            resources.enter_context(patch.object(cv, name))
        cv.getWindowProperty.return_value = 1
        self.camera = Mock()
        self.camera.read.return_value = (True, render())
        self.wrist = Mock()
        self.wrist.read.return_value = (True, np.ones((480, 640, 3), np.uint8))
        cv.VideoCapture.side_effect = [self.camera, self.wrist]
        self.args = SimpleNamespace(camera=0, wrist=1, width=1920, height=1080, color="all",
                                    shape="all", image=None, once=False, reset_grid=False)

    def test_filters_save_and_release(self):
        cv.waitKey.side_effect = map(ord, "rcfsq")
        with ExitStack() as stack:
            self.assertEqual(app.run(self.args, stack), 0)
        self.camera.release.assert_called_once()
        self.wrist.release.assert_called_once()
        with ZipFile(next(self.temp.glob("*.zip"))) as archive:
            self.assertIn("wrist.png", archive.namelist())
            result = json.loads(archive.read("report.json"))
            selected = [i for i in result["objects"] if i["selected"]]
            self.assertEqual([(i["color"], i["shape"]) for i in selected], [("green", "cylinder")])

    def test_release_on_camera_error(self):
        self.wrist.read.return_value = (False, None)
        with self.assertRaises(RuntimeError), ExitStack() as stack:
            app.run(self.args, stack)
        self.camera.release.assert_called_once()
        self.wrist.release.assert_called_once()

    def test_manual_corners(self):
        self.args.wrist = None
        raw = render([], shift=102)
        self.camera.read.return_value = (True, raw)

        def keys():
            yield ord("g")
            click = cv.setMouseCallback.call_args.args[1]
            _, (x, y, w, h) = app.display.camera_view(raw, [])
            for a, b in [(762, 80), (1482, 59), (1640, 1000), (713, 1058)]:
                click(cv.EVENT_LBUTTONDOWN, round(x+w*a/1920), round(y+h*b/1080), 0, None)
                yield -1
            yield ord("q")

        cv.waitKey.side_effect = keys()
        with ExitStack() as stack:
            self.assertEqual(app.run(self.args, stack), 0)
        self.assertEqual(len(json.loads(app.ANCHORS.read_text())), 4)
