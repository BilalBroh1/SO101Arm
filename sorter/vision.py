"""Compare connected colour regions with projected solids of known dimensions."""
from dataclasses import dataclass
from functools import lru_cache

import cv2 as cv
import numpy as np

# Initial camera and fixed box estimates in the physical board frame.
CAMERA_XY = np.float32([330.2, 0])
CAMERA_HEIGHT = 876.3
ANGLE_STEP = 3
BOX = ((265., 460.), (114.3, 50.8), 59.)
ARM = np.int32([[460, 250], [550, 230], [550, 385], [460, 345]])
COLORS = ("green", "red", "blue")
SHAPES = ("cylinder", "cube", "triangle")


def box_polygon(margin=0):
    centre, size, angle = BOX
    return np.int32(cv.boxPoints((centre, tuple(s + margin*2 for s in size), angle)))


def masks(board):
    hsv = cv.cvtColor(board, cv.COLOR_BGR2HSV)
    hue, sat, val = cv.split(hsv)
    allowed = ((sat >= 65) & (val >= 24)).astype(np.uint8)
    cv.fillConvexPoly(allowed, box_polygon(25), 0)
    cv.fillConvexPoly(allowed, ARM, 0)
    kernel = cv.getStructuringElement(cv.MORPH_ELLIPSE, (3, 3))
    for color, region in zip(COLORS, ((hue >= 45) & (hue < 92),
                                      (hue <= 11) | (hue >= 168),
                                      (hue >= 92) & (hue <= 137))):
        mask = allowed * region.astype(np.uint8) * 255
        yield color, cv.morphologyEx(mask, cv.MORPH_CLOSE, kernel, iterations=2)


def footprint(shape, angle):
    # Angle is clockwise from +X in the rectified image. Triangle at zero
    # has its apex pointing towards the wall (-Y).
    if shape == "cylinder":
        t = np.arange(64) * (2 * np.pi / 64)
        return np.column_stack((np.cos(t), np.sin(t))) * 17.5
    if shape == "cube":
        pts = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * 17.5
    else:
        h = 20 * np.sqrt(3)
        pts = np.array([[0, -2*h/3], [20, h/3], [-20, h/3]])
    c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
    return pts @ [[c, s], [-s, c]]


@lru_cache
def projections(shape, pose):
    """Precompute projected outlines relative to a variable centre on the board.

    For each vertex p at height z, its image on the board plane is
    p + (p - camera_xy) * z / (camera_height - z). Only the centre varies
    between detections. Each template covers the distinct angles of a solid.
    """
    if pose == "upright":
        period = {"cylinder": 1, "cube": 90, "triangle": 120}[shape]
        base = np.stack([footprint(shape, a) for a in range(0, period, ANGLE_STEP)])
        xy = np.concatenate([base, base], axis=1)
        z = np.repeat([0., 35.], base.shape[1])
    else:
        # Extrude the end cross-section along the horizontal 35 mm axis.
        if shape == "triangle":
            lateral = [-20., 20., 0.]
            height = [0., 0., 20*np.sqrt(3)]
        else:
            t = np.arange(64) * (2*np.pi/64)
            lateral = 17.5*np.cos(t)
            height = 17.5*(1+np.sin(t))
        ends = np.column_stack((np.repeat([-17.5, 17.5], len(lateral)), np.tile(lateral, 2)))
        z = np.tile(height, 2)
        angles = np.radians(np.arange(0, 180, ANGLE_STEP))
        c, s = np.cos(angles), np.sin(angles)
        rotations = np.stack([c, s, -s, c], axis=1).reshape(-1, 2, 2)
        xy = ends @ rotations
    ratio = z[:, None] / (CAMERA_HEIGHT - z[:, None])
    return xy * (1+ratio), ratio


def centroid(polygon):
    moments = cv.moments(polygon)
    return np.array([moments["m10"], moments["m01"]]) / moments["m00"]


@dataclass
class Detection:
    color: str
    shape: str
    pose: str
    x_mm: float
    y_mm: float
    angle_deg: int | None
    overlap: float
    gap: float
    contour: np.ndarray

    def matches(self, color, shape):
        return (self.pose == "upright" and self.shape != "unknown" and color in ("all", self.color)
                and shape in ("all", self.shape))

    def record(self, color, shape):
        return dict(color=self.color, shape=self.shape, pose=self.pose, x_mm=self.x_mm, y_mm=self.y_mm,
                    angle_deg=self.angle_deg, overlap=self.overlap, gap=self.gap,
                    selected=self.matches(color, shape))


def fit(contour, color):
    """Fit each solid in its stable resting poses on the rectified board."""
    observed = cv.convexHull(contour).astype(np.float32)
    centre = centroid(observed)
    area = cv.contourArea(observed)
    scores = []
    for shape in SHAPES:
        poses = ("upright",) if shape == "cube" else ("upright", "side")
        best = None
        for pose in poses:
            vertices, ratio = projections(shape, pose)
            outlines = np.float32(vertices + centre + (centre - CAMERA_XY) * ratio)
            for index, outline in enumerate(outlines):
                hull = cv.convexHull(outline)
                offset = centre - centroid(hull)
                hull += np.float32(offset)
                common, _ = cv.intersectConvexConvex(observed, hull)
                iou = common / (area + cv.contourArea(hull) - common)
                if best is None or iou > best[0]:
                    best = (iou, shape, pose, index * ANGLE_STEP, centre + offset)
        scores.append(best)
    # Compare distinct shapes. Two orientations of the same cylinder can
    # have nearly identical outlines, particularly at the far end of the board.
    scores.sort(reverse=True)
    score, shape, pose, angle, xy = scores[0]
    gap = score - scores[1][0]
    min_gap = 0.03 if pose == "side" else 0.025
    if score < 0.76 or gap < min_gap or cv.contourArea(contour) < 0.84 * area:
        shape = pose = "unknown"
    if pose == "unknown" or (shape == "cylinder" and pose == "upright"):
        angle = None
    return Detection(color, shape, pose, *[round(float(v), 1) for v in xy], angle,
                     round(score, 3), round(gap, 3), contour)


def detect(board):
    items = []
    combined = np.zeros_like(board)
    for color, mask in masks(board):
        combined[mask > 0] = board[mask > 0]
        contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            x, y, w, h = cv.boundingRect(contour)
            if not (21 <= w <= 67 and 21 <= h <= 87 and 400 < cv.contourArea(contour) < 2700):
                continue
            item = fit(contour, color)
            if x == 0 or y == 0 or x+w == board.shape[1] or y+h == board.shape[0]:
                item.shape, item.pose, item.angle_deg = "unknown", "unknown", None
            items.append(item)
    return sorted(items, key=lambda item: (item.y_mm, item.x_mm)), combined
