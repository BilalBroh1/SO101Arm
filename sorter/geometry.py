"""Fixed camera and collection box for the marked 551 x 701 board view."""
import cv2 as cv
import numpy as np

CAMERA_XY = np.array([330.2, 0.])
CAMERA_HEIGHT = 876.3
BOX_HEIGHT = 63.5
BOX_SIZE = (114.3, 50.8)

# Traced from the marked test set 1 view and checked against the original
# rectified edges. The first three rim vertices have visible walls below them.
OPENING_PX = np.int32([[201, 458], [250, 430], [314, 532], [265, 558]])
WALL_BASE_PX = np.int32([[213, 422], [256, 395], [315, 495]])
OPENING_CENTER_PX = OPENING_PX.mean(axis=0)

# The grid rectification assumes z=0. Intersect the viewing ray with the
# rim plane instead before estimating the opening's physical board XY.
BOX_XY = CAMERA_XY + (OPENING_CENTER_PX - CAMERA_XY) * (1 - BOX_HEIGHT / CAMERA_HEIGHT)
_long_axis = OPENING_PX[2:].mean(axis=0) - OPENING_PX[:2].mean(axis=0)
BOX_ANGLE = float(np.degrees(np.arctan2(_long_axis[1], _long_axis[0])))

# Keep the existing 25 mm clearance around the footprint and also exclude
# raised surfaces that project beyond that clearance in the camera image.
_clearance = cv.boxPoints((tuple(BOX_XY), tuple(d + 50 for d in BOX_SIZE), BOX_ANGLE))
BOX_EXCLUSION = cv.convexHull(np.int32(np.rint(np.vstack((_clearance, OPENING_PX, WALL_BASE_PX)))))


def box_estimate():
    """Report board millimetres separately from image pixels. No robot pose."""
    return dict(center=BOX_XY.round(1).tolist(), size=BOX_SIZE, angle_deg=round(BOX_ANGLE, 1),
                height_mm=BOX_HEIGHT, source="fixed_annotation", motion_verified=False,
                rectified_opening_px=OPENING_PX.tolist(),
                rectified_opening_center_px=OPENING_CENTER_PX.tolist(),
                rectified_wall_base_px=WALL_BASE_PX.tolist())
