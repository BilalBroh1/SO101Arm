"""OpenCV dashboard. Draw on copies so saved inputs stay unmodified."""
import cv2 as cv
import numpy as np

from .geometry import BOX_EXCLUSION, OPENING_CENTER_PX, OPENING_PX, WALL_BASE_PX
from .vision import ARM

BG = (27, 22, 17)
PANEL = (42, 34, 27)
TEXT = (248, 245, 239)
DIM = (183, 169, 153)
MINT = (183, 231, 96)
AMBER = (80, 190, 255)
CYAN = (248, 219, 44)
BROWN = (37, 91, 161)
SWATCH = {"blue": (254, 155, 91), "red": (107, 106, 255), "green": (133, 212, 71)}
WIDTH, HEIGHT = 1200, 846
SAVE = (1055, 12, 1176, 50)
# Display boundary traced from the user's 810 x 360 reference view.
# Normalized coordinates keep the same framing at different capture sizes.
WORKSPACE_OUTLINE = np.array([
    (140, 154), (185, 155), (186, 114), (211, 33),
    (601, 22), (615, 126), (647, 218), (676, 359),
    (181, 359), (186, 317), (184, 230), (140, 222),
], np.float32) / (810, 360)


def label(img, text, x, y, color=TEXT, scale=.54, weight=1):
    cv.putText(img, str(text), (x, y), cv.FONT_HERSHEY_SIMPLEX, scale, color, weight, cv.LINE_AA)


def panel():
    canvas = np.full((HEIGHT, WIDTH, 3), BG, np.uint8)
    label(canvas, "SO-101   /   Sorting vision", 24, 40, TEXT, .8, 2)
    label(canvas, "MOTION OFF", 438, 38, MINT, .54, 1)
    cv.rectangle(canvas, SAVE[:2], SAVE[2:], MINT, -1)
    label(canvas, "Save  [S]", 1074, 37, BG, .54, 1)
    return canvas


def fit_image(canvas, img, x, y, width, height):
    h, w = img.shape[:2]
    scale = min(width/w, height/h)
    nw, nh = round(w*scale), round(h*scale)
    x, y = x + (width-nw)//2, y + (height-nh)//2
    canvas[y:y+nh, x:x+nw] = cv.resize(img, (nw, nh), interpolation=cv.INTER_AREA)
    return x, y, nw, nh


def workspace_preview(frame):
    """Crop the displayed overhead image without changing detection inputs."""
    height, width = frame.shape[:2]
    outline = np.rint(WORKSPACE_OUTLINE * (width, height)).astype(np.int32)
    outline[:, 0] = np.clip(outline[:, 0], 0, width-1)
    outline[:, 1] = np.clip(outline[:, 1], 0, height-1)
    mask = np.zeros((height, width), np.uint8)
    cv.fillPoly(mask, [outline], 255)
    masked = np.full_like(frame, BG)
    masked[mask != 0] = frame[mask != 0]
    left, top, crop_width, crop_height = cv.boundingRect(outline)
    return masked[top:top+crop_height, left:left+crop_width].copy()


def camera_view(frame, points, wrist=None):
    canvas = panel()
    if points is None:
        message = "No reliable grid. Press G to mark the four corner dots.   R  Retry     Q  Quit"
    else:
        name = ("TOP LEFT", "TOP RIGHT", "BOTTOM RIGHT", "BOTTOM LEFT")[len(points)]
        message = f"Click the {name} outer dot in this image.   G  Restart     Esc  Cancel"
        cv.rectangle(canvas, SAVE[:2], SAVE[2:], BG, -1)
    label(canvas, message, 25, 83, AMBER, .68)
    # Calibration clicks map directly to the full sensor image. Show that
    # image while selecting corners, and the cropped preview in normal use.
    preview = frame if points is not None else workspace_preview(frame)
    area = fit_image(canvas, preview, 20, 103, WIDTH-40, HEIGHT-116)
    x, y, w, h = area
    for px, py in points or []:
        cv.drawMarker(canvas, (x+round(px*w), y+round(py*h)), MINT, cv.MARKER_CROSS, 22, 2)
    if wrist is not None and points is None:
        fit_image(canvas, wrist, 24, 720, 144, 108)
    return canvas, area


def overlay(board, items, color, shape):
    out = board.copy()
    shaded = board.copy()
    cv.fillConvexPoly(shaded, ARM, BG)
    cv.fillConvexPoly(shaded, BOX_EXCLUSION, BG)
    cv.addWeighted(shaded, .32, out, .68, 0, out)
    # Only the two outward-facing walls are visible from the fixed camera.
    cv.polylines(out, [WALL_BASE_PX], False, BROWN, 2, cv.LINE_AA)
    for rim, base in zip(OPENING_PX, WALL_BASE_PX):
        cv.line(out, tuple(rim), tuple(base), BROWN, 2, cv.LINE_AA)
    cv.polylines(out, [OPENING_PX], True, CYAN, 2, cv.LINE_AA)
    centre = tuple(np.rint(OPENING_CENTER_PX).astype(int))
    cv.drawMarker(out, centre, CYAN, cv.MARKER_CROSS, 14, 2, cv.LINE_AA)
    for i, item in enumerate(items, 1):
        ink = MINT if item.matches(color, shape) else AMBER if item.pose != "upright" else TEXT
        cv.drawContours(out, [item.contour], -1, ink, 2, cv.LINE_AA)
        x, y = round(item.x_mm), round(item.y_mm)
        cv.drawMarker(out, (x, y), TEXT, cv.MARKER_CROSS, 10, 2)
        bx, by = min(535, x+24), max(15, y-24)
        cv.circle(out, (bx, by), 13, BG, -1, cv.LINE_AA)
        label(out, i, bx-5 if i < 10 else bx-10, by+5, ink, .5, 1)
    return out


def dashboard(frame, wrist, grid, board, items, color, shape, status):
    canvas = panel()
    label(canvas, status, 640, 38, MINT, .52)
    canvas[87:788, 47:598] = overlay(board, items, color, shape)
    for x in range(0, 551, 100):
        label(canvas, x, 40+x, 79, DIM, .4)
    for y in range(0, 701, 100):
        label(canvas, y, 10, 92+y, DIM, .4)
    label(canvas, "mm", 572, 79, DIM, .4)

    canvas[66:788, 622:1177] = PANEL
    label(canvas, f"GRID    {len(grid.pixels)} / 180 dots     |     Fit RMS  {grid.error:.1f} mm", 640, 94, MINT)
    raw = frame.copy()
    for pt in grid.pixels:
        cv.circle(raw, tuple(np.rint(pt).astype(int)), max(2, frame.shape[1]//350), MINT, 1)
    raw = workspace_preview(raw)
    if wrist is None:
        fit_image(canvas, raw, 638, 110, 523, 213)
    else:
        fit_image(canvas, raw, 635, 110, 341, 210)
        fit_image(canvas, wrist, 983, 110, 181, 210)
    for x, ink, title in ((640, CYAN, "Opening"), (770, BROWN, "Walls")):
        cv.line(canvas, (x, 339), (x+18, 339), ink, 4, cv.LINE_AA)
        label(canvas, title, x+27, 345, TEXT, .51)
    label(canvas, "Only upright pieces selectable", 880, 345, DIM, .51)
    count = sum(i.matches(color, shape) for i in items)
    label(canvas, f"{count} selected   /   {len(items)} candidates", 640, 393, TEXT, .75, 2)
    label(canvas, f"[C] Color   {color.upper()}", 640, 428, MINT)
    label(canvas, f"[F] Shape   {shape.upper()}", 881, 428, MINT)
    columns = (640, 700, 770, 859, 944, 999, 1053, 1111)
    for x, title in zip(columns, ("ID", "COLOR", "SHAPE", "POSE", "X", "Y", "DEG", "FIT")):
        label(canvas, title, x, 466, DIM, .43)
    for idx, item in enumerate(items[:9]):
        y = 496 + idx*33
        selected = item.matches(color, shape)
        ink = MINT if selected else DIM
        cv.circle(canvas, (686, y-6), 5, SWATCH[item.color], -1, cv.LINE_AA)
        pose_ink = AMBER if item.pose != "upright" else ink
        cells = (f"{idx+1}{' *' if selected else ''}", item.color, item.shape, item.pose,
                 round(item.x_mm), round(item.y_mm),
                 "-" if item.angle_deg is None else item.angle_deg, f"{item.overlap:.2f}")
        inks = (ink, TEXT, TEXT, pose_ink, ink, ink, ink, ink)
        for x, value, cell_ink in zip(columns, cells, inks):
            label(canvas, value, x, y, cell_ink, .48)
    if not items:
        label(canvas, "Place separated pieces on the grid.", 641, 506, DIM)
    if len(items) > 9:
        label(canvas, "More candidates in saved report", 641, 782, AMBER, .42)
    label(canvas, "G   Set corners       R   Recalibrate       C / F   Cycle filters       S   Save capture       Q   Quit", 47, 825, DIM, .57)
    return canvas
