"""Occupancy detector for the real board: four AprilTags give the board, piece colour gives the squares.

Plugged into vision_adapter_node with ``output:=occupancy`` (``observation:=occupancy`` on
robot.launch.py):

    detector:=chess_brain.tag_color_detector:detect

It returns the names of the squares that hold a piece, or None when the board cannot be read. It does
not tell the pieces apart: chess_brain works out the move from which squares changed.

How it works, on one BGR frame:

1. Find the AprilTags (family 36h11) ids 0-3. All four must be seen, else None (a hand or the arm over
   a tag, or the camera moved).
2. Map the picture onto the sheet with the homography from the four tag centres, at ``px_per_mm``.
   Sheet frame, mm: x from the a-file edge of the playing area towards the h-file, y from the rank-8
   edge towards rank 1 (the frame of the printed sheet as seen with rank 8 at the top).
3. In each square, take the central part (``inner_mm``) and count the pixels whose HSV colour is a
   piece colour (``colors``). A square whose share is at least ``min_fraction`` is occupied.
4. Refuse to answer (None) when something that is not a piece lies on the board:
   - a coloured blob larger than ``max_blob_mm2`` (a hand is skin coloured: it passes the orange test);
   - a dark square that looks bright and grey (the arm or a sleeve over it): share of such pixels at
     least ``occluded_fraction``.

Every number can be changed with the node's ``detector_config`` parameter (a JSON object); keys are
the names in DEFAULTS. Measured on the lab bench on 2026-12-04 (Logitech C920 about 0.9 m above the
board, room light): a piece fills 0.45-0.85 of its square's centre, an empty square 0.00-0.01.

Limits, known: the arm parked over the board hides squares (at the WORK pose it hides c8-f8 from a
camera straight above); those squares then read empty or the frame is refused. Park it at RETRACT
(``park:=retract``) when the camera plays.
"""

from __future__ import annotations

from typing import Dict, List, Optional, Sequence

DEFAULTS: Dict[str, object] = {
    # tag id -> centre on the sheet (mm, frame of step 2). The v4 print: 30 mm tags in the corner
    # cells of the 12 x 8 sheet, 60 mm outside the a- and h-files, in the middle of ranks 8 and 1.
    "tags": {"0": [-60.0, 20.0], "1": [380.0, 20.0], "2": [380.0, 300.0], "3": [-60.0, 300.0]},
    "square_mm": 40.0,
    "px_per_mm": 2.0,
    "inner_mm": 28.0,             # side of the central part of a square that is looked at
    "min_fraction": 0.25,         # share of piece-coloured pixels that makes a square occupied
    # OpenCV HSV (H 0-179): [h_min, h_max, s_min, v_min] per piece colour. Measured on the bench:
    # orange print H 9-17, S mostly above 150; purple print H 116-120, S 121-189, V 80-163;
    # the sheet's dark squares H 92-108, S 57-123, V 44-77 (bluish: keep purple's h_min above them).
    "colors": {"orange": [3, 32, 100, 90], "purple": [112, 140, 100, 60]},
    "max_blob_mm2": 2500.0,       # one piece 500-930 mm2 from above, two touching neighbours 1200; a hand is more
    "occluded_fraction": 0.30,    # share of bright grey pixels on a dark square that means "covered"
    "grey_s_max": 60,
    "grey_v_min": 120,
}


def _config(camera: Optional[dict]) -> dict:
    merged = dict(DEFAULTS)
    if camera and isinstance(camera.get("config"), dict):
        merged.update(camera["config"])
    return merged


def _find_tags(cv2, gray) -> Dict[int, Sequence[float]]:
    """Centres (pixels) of the 36h11 tags in the picture, by id. Works with OpenCV 4.6 and 4.7+."""
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    if hasattr(aruco, "ArucoDetector"):
        corners, ids, _ = aruco.ArucoDetector(dictionary, aruco.DetectorParameters()).detectMarkers(gray)
    else:
        corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=aruco.DetectorParameters_create())
    if ids is None:
        return {}
    return {int(i): q.reshape(4, 2).mean(axis=0) for q, i in zip(corners, ids.ravel())}


def board_view(image_bgr, config: Optional[dict] = None):
    """The picture mapped onto the playing area plus a 20 mm margin, or None if a tag is missing.
    Returns (view_bgr, origin_px): the playing area's rank-8 / a-file corner is at origin_px."""
    import cv2
    import numpy as np

    cfg = dict(DEFAULTS, **(config or {}))
    tags = {int(k): v for k, v in dict(cfg["tags"]).items()}
    found = _find_tags(cv2, cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY))
    if not all(t in found for t in tags):
        return None
    s = float(cfg["px_per_mm"])
    side = 8 * float(cfg["square_mm"])
    xs = [p[0] for p in tags.values()]
    ys = [p[1] for p in tags.values()]
    left = min(min(xs), 0.0) - 20.0
    top = min(min(ys), 0.0) - 20.0
    right = max(max(xs), side) + 20.0
    bottom = max(max(ys), side) + 20.0
    order = sorted(tags)
    src = np.float32([found[t] for t in order])
    dst = np.float32([[(tags[t][0] - left) * s, (tags[t][1] - top) * s] for t in order])
    if len(order) == 4:
        h = cv2.getPerspectiveTransform(src, dst)
    else:
        h, _ = cv2.findHomography(src, dst)
    view = cv2.warpPerspective(image_bgr, h, (int(round((right - left) * s)), int(round((bottom - top) * s))))
    return view, (-left * s, -top * s)


def square_shares(image_bgr, config: Optional[dict] = None):
    """Per square: share of piece-coloured pixels, and share of bright grey pixels (for the checks).
    Returns (shares, grey, blobs_mm2, view) or None if the board's tags are not all seen.
    shares / grey: dict square name -> float. blobs_mm2: areas of the coloured blobs on the board."""
    import cv2
    import numpy as np

    cfg = dict(DEFAULTS, **(config or {}))
    got = board_view(image_bgr, cfg)
    if got is None:
        return None
    view, (ox, oy) = got
    s = float(cfg["px_per_mm"])
    sq = float(cfg["square_mm"])
    hsv = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)
    h, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    piece = np.zeros(h.shape, dtype=bool)
    for h_min, h_max, s_min, v_min in dict(cfg["colors"]).values():
        piece |= (h >= h_min) & (h <= h_max) & (sat >= s_min) & (val >= v_min)
    grey = (sat <= int(cfg["grey_s_max"])) & (val >= int(cfg["grey_v_min"]))

    # coloured blobs on the playing area only (pieces beside the board are not looked at)
    x0, y0 = int(round(ox)), int(round(oy))
    x1, y1 = int(round(ox + 8 * sq * s)), int(round(oy + 8 * sq * s))
    board_mask = np.zeros(h.shape, dtype=np.uint8)
    board_mask[y0:y1, x0:x1] = piece[y0:y1, x0:x1]
    n, _, stats, _ = cv2.connectedComponentsWithStats(board_mask)
    blobs = [float(stats[i, cv2.CC_STAT_AREA]) / (s * s) for i in range(1, n)]

    inner = float(cfg["inner_mm"])
    margin = (sq - inner) / 2.0
    shares, greys = {}, {}
    for rank_row in range(8):            # 0 = rank 8
        for f in range(8):
            ya = int(round(oy + (rank_row * sq + margin) * s))
            xa = int(round(ox + (f * sq + margin) * s))
            n_px = int(round(inner * s))
            name = "abcdefgh"[f] + str(8 - rank_row)
            shares[name] = float(piece[ya:ya + n_px, xa:xa + n_px].mean())
            greys[name] = float(grey[ya:ya + n_px, xa:xa + n_px].mean())
    return shares, greys, blobs, view


def _dark(name: str) -> bool:
    """a1 is a dark square."""
    return ("abcdefgh".index(name[0]) + int(name[1])) % 2 == 1


def detect(image_bgr, camera: Optional[dict] = None) -> Optional[List[str]]:
    """The squares that hold a piece, e.g. ["a1", "e4"], or None if the board cannot be read."""
    cfg = _config(camera)
    got = square_shares(image_bgr, cfg)
    if got is None:
        return None
    shares, greys, blobs, _ = got
    if any(area > float(cfg["max_blob_mm2"]) for area in blobs):
        return None                      # a hand (or something large and orange) on the board
    if any(greys[n] >= float(cfg["occluded_fraction"]) for n in greys if _dark(n)):
        return None                      # the arm or a sleeve over a dark square
    return sorted(n for n, v in shares.items() if v >= float(cfg["min_fraction"]))
