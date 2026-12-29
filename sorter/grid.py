"""Calibrate the 12 x 15 dot grid from the wall camera. All distances in mm."""
from dataclasses import dataclass

import cv2 as cv
import numpy as np

PITCH = 50
SIZE = (550, 700)  # span between extreme dot centres
# Clockwise as seen by the camera, beginning at image top left.
SEED = np.float32([[663, 73], [1384, 56], [1544, 1004], [607, 1063]]) / (1920, 1080)
CORNERS = np.float32([[550, 700], [0, 700], [0, 0], [550, 0]])
DOTS = np.float32([(x, y) for y in range(0, 701, PITCH) for x in range(0, 551, PITCH)])


def project(points, transform):
    return cv.perspectiveTransform(np.float32(points).reshape(-1, 1, 2), transform)[:, 0]


def find_dots(gray):
    # Local contrast survives shadows. Work at the native camera resolution.
    scale = gray.shape[1] / 1920
    radius = max(2, round(6 * scale))
    kernel = cv.getStructuringElement(cv.MORPH_ELLIPSE, (2 * radius + 1,) * 2)
    dark = cv.morphologyEx(gray, cv.MORPH_BLACKHAT, kernel)
    _, labels = cv.threshold(dark, 45, 255, cv.THRESH_BINARY)
    _, _, stats, centres = cv.connectedComponentsWithStats(labels)
    w, h, a = stats[:, 2:].T
    ok = ((a >= max(2, 6 * scale**2)) & (a <= 85 * scale**2)
          & (np.maximum(w, h) <= max(3, 12 * scale))
          & (w <= 2 * h) & (h <= 2 * w) & (a >= 0.36 * w * h))
    return centres[ok].astype(np.float32)


@dataclass
class Grid:
    pixels: np.ndarray
    world: np.ndarray
    error: float
    map_x: np.ndarray
    map_y: np.ndarray

    def rectify(self, frame):
        return cv.remap(frame, self.map_x, self.map_y, cv.INTER_LINEAR)


def calibrate(frame, seed=SEED):
    """Use a rough camera pose to index dots, then robustly refine from observations."""
    h, w = frame.shape[:2]
    anchors = np.float32(seed * [w, h])
    if not cv.isContourConvex(anchors) or cv.contourArea(anchors, oriented=True) < w*h*0.08:
        return None
    matrix = cv.getPerspectiveTransform(anchors, CORNERS)
    candidates = find_dots(cv.cvtColor(frame, cv.COLOR_BGR2GRAY))
    for limit in (23, 15, 10):
        mm = project(candidates, matrix) if len(candidates) else candidates
        snapped = np.rint(mm / PITCH) * PITCH
        distance = np.linalg.norm(mm - snapped, axis=1)
        keep = (distance < limit) & ((snapped >= 0) & (snapped <= SIZE)).all(axis=1)
        order = np.argsort(distance[keep])
        world, index = np.unique(snapped[keep][order], axis=0, return_index=True)
        pix = candidates[keep][order[index]]
        if len(pix) < 60:
            return None
        matrix, inliers = cv.findHomography(pix, world, cv.USAC_DEFAULT, limit * 0.8)
        if matrix is None:
            return None
        valid = inliers.ravel().astype(bool)
        pix, world = pix[valid], world[valid]

    # Require evidence on all four outer lines to reject a whole-row/column slip.
    if len(pix) < 75 or any(np.sum(world[:, i] == edge) < 4
                            for i in (0, 1) for edge in (0, SIZE[i])):
        return None

    # Correct smooth lens distortion left by a planar homography. Check the
    # residual on interleaved held-out dots before fitting the final remap.
    def basis(points):
        x, y = (points / (np.array(SIZE) / 2) - 1).T
        return np.stack([np.ones_like(x), x, y, x*y, x*x, y*y,
                         x**3, x*x*y, x*y*y, y**3], axis=1)

    inverse = np.linalg.inv(matrix)
    design = basis(world)
    residual = pix - project(world, inverse)
    hold = (world[:, 0] / PITCH + 2 * world[:, 1] / PITCH) % 4 == 0
    if hold.sum() < 10:
        return None
    coeff = np.linalg.lstsq(design[~hold], residual[~hold], rcond=None)[0]
    predicted = project(world[hold], inverse) + design[hold] @ coeff
    errors = np.linalg.norm(project(predicted, matrix) - project(pix[hold], matrix), axis=1)
    rms = float(np.sqrt(np.mean(errors**2)))
    if not np.isfinite(rms) or rms > 3:
        return None
    coeff = np.linalg.lstsq(design, residual, rcond=None)[0]
    # One pixel per mm. Interpolate a sparse grid of source coordinates.
    nodes = np.float32([(x, y) for y in range(0, 701, 10) for x in range(0, 551, 10)])
    sources = np.float32(project(nodes, inverse) + basis(nodes) @ coeff).reshape(71, 56, 2)
    yy, xx = np.indices((701, 551), np.float32)
    maps = cv.remap(sources, xx / 10, yy / 10, cv.INTER_LINEAR)
    return Grid(pix, world, rms, *cv.split(maps))


def aligned(frame, grid):
    """Require dark dots at previously matched locations on every new frame."""
    gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
    x, y = np.rint(grid.pixels).astype(int).T
    r = max(2, round(frame.shape[1] / 225))
    h, w = gray.shape
    valid = (x >= r) & (x < w-r) & (y >= r) & (y < h-r)
    x, y = x[valid], y[valid]
    neighbors = np.stack([gray[y, x-r], gray[y, x+r], gray[y-r, x], gray[y+r, x]])
    return np.sum(neighbors.mean(axis=0) - gray[y, x] > 25) >= 0.50 * len(grid.pixels)
