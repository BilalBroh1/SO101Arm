"""Check the overhead display crop and the full-frame calibration mapping."""
import unittest
import numpy as np
from sorter import display


class TestWorkspacePreview(unittest.TestCase):
    def test_polygon_keeps_board_and_arm_and_hides_surroundings(self):
        frame = np.full((360, 810, 3), (35, 90, 140), np.uint8)
        original = frame.copy()
        crop = display.workspace_preview(frame)
        # Bounding box begins at (140, 22) in the supplied reference view.
        np.testing.assert_array_equal(crop[180-22, 155-140], frame[180, 155])
        np.testing.assert_array_equal(crop[200-22, 400-140], frame[200, 400])
        np.testing.assert_array_equal(crop[0, 0], display.BG)
        self.assertEqual(crop.shape, (338, 537, 3))
        np.testing.assert_array_equal(frame, original)

    def test_scaled_capture_and_calibration_mapping(self):
        frame = np.full((720, 1620, 3), 120, np.uint8)
        cropped = display.workspace_preview(frame)
        self.assertLess(cropped.shape[1], frame.shape[1])
        normal, (_, _, normal_width, normal_height) = display.camera_view(frame, None)
        manual, (_, _, manual_width, manual_height) = display.camera_view(frame, [])
        self.assertAlmostEqual(manual_width/manual_height, 1620/720, delta=.01)
        self.assertAlmostEqual(normal_width/normal_height, cropped.shape[1]/cropped.shape[0], delta=.01)
        self.assertEqual(normal.shape, manual.shape)
