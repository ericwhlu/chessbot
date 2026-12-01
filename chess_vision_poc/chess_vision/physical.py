"""Read orange prints on the tagged 12-by-8 lab board from camera pixels."""
import cv2
import numpy as np

from .vision import CELL, Detector

TAG_POSITIONS = np.float32([[-1.5, .5], [9.5, .5], [9.5, 7.5], [-1.5, 7.5]])
TAG_IDS = (0, 1, 2, 3)
PLAYING_CORNERS = np.float32([[[0, 0], [8, 0], [8, 8], [0, 8]]])
LAYOUT_CORNERS = np.float32([[[-2, 0], [10, 0], [10, 8], [-2, 8]]])
CAPTURE_COLUMNS = {0: 'L2', 1: 'L1', 10: 'R1', 11: 'R2'}
RESERVED_CELLS = {(0, 0), (0, 11), (7, 0), (7, 11)}
LAYOUT_PIXELS = np.float32([[0, 0], [12 * CELL, 0], [12 * CELL, 8 * CELL], [0, 8 * CELL]])


class PaperBoardDetector:
    def __init__(self):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.tags = cv2.aruco.ArucoDetector(dictionary, params)
        self.pieces = Detector()

    def detect(self, frame):
        """Return the report and annotated full layout from a BGR frame."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.tags.detectMarkers(gray)
        centers = {}
        if ids is not None:
            for tag_id, quad in zip(ids.ravel(), corners):
                if tag_id in TAG_IDS:
                    if tag_id in centers:
                        raise ValueError("Duplicate board tag IDs in view. Use one tagged board.")
                    centers[tag_id] = quad.reshape(4, 2).mean(axis=0)
        missing = sorted(set(TAG_IDS) - centers.keys())
        if missing:
            raise ValueError(f"AprilTags missing: {missing}. Keep all four corner tags in view.")
        tag_centers = np.float32([centers[tag_id] for tag_id in TAG_IDS])
        if not cv2.isContourConvex(tag_centers) or cv2.contourArea(tag_centers, oriented=True) < 100:
            raise ValueError("Invalid tag arrangement. Check the printed board and camera orientation.")

        board_to_image = cv2.getPerspectiveTransform(TAG_POSITIONS, tag_centers)
        playing = cv2.perspectiveTransform(PLAYING_CORNERS, board_to_image)[0]
        layout = cv2.perspectiveTransform(LAYOUT_CORNERS, board_to_image)[0]
        height, width = frame.shape[:2]
        if not np.isfinite(layout).all() or np.any(layout < 0) or np.any(layout >= [width, height]):
            raise ValueError("Full board is outside the frame. Include both capture areas with some margin.")
        calibration = {'corners': playing.tolist(), 'image_size': [width, height]}

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        foreground = cv2.inRange(hsv, (3, 85, 55), (32, 255, 255))
        # The existing matcher treats bright silhouettes on neutral gray as one side.
        neutral = np.where(foreground > 0, 245, 128).astype(np.uint8)
        rgb = cv2.cvtColor(neutral, cv2.COLOR_GRAY2RGB)
        result = self.pieces.detect(rgb, calibration)

        transform = cv2.getPerspectiveTransform(layout, LAYOUT_PIXELS)
        size = (12 * CELL, 8 * CELL)
        layout_mask = cv2.warpPerspective(foreground, transform, size)
        slots = read_capture_slots(layout_mask)
        result.update(calibration=calibration, tag_centers=tag_centers.tolist(),
                      layout_corners=layout.tolist(), capture_slots=slots)
        debug = cv2.warpPerspective(frame, transform, size)
        draw_layout(debug, result['matrix'], slots)
        return result, debug, layout_mask


def read_capture_slots(mask):
    slots = []
    for column, label in CAPTURE_COLUMNS.items():
        for row in range(8):
            if (row, column) in RESERVED_CELLS:
                state = 'reserved'
            else:
                x, y = column * CELL, row * CELL
                interior = mask[y + 4:y + CELL - 4, x + 4:x + CELL - 4]
                state = 'occupied' if np.count_nonzero(interior > 127) > 70 else 'free'
            slots.append({'slot': label, 'rank': 8 - row, 'state': state})
    return slots


def draw_layout(board, matrix, slots):
    for col in range(13):
        x = min(col * CELL, board.shape[1] - 1)
        color = (80, 220, 245) if col in (2, 10) else (110, 125, 135)
        cv2.line(board, (x, 0), (x, board.shape[0] - 1), color, 1)
    for row in range(9):
        y = min(row * CELL, board.shape[0] - 1)
        cv2.line(board, (0, y), (board.shape[1] - 1, y), (110, 125, 135), 1)

    def label(col, row, text):
        x, y = col * CELL + 2, row * CELL + 2
        cv2.rectangle(board, (x, y), (x + CELL - 5, y + 13), (32, 26, 20), -1)
        cv2.putText(board, text, (x + 2, y + 10), cv2.FONT_HERSHEY_SIMPLEX,
                    .31, (200, 244, 220), 1, cv2.LINE_AA)

    for row, rank in enumerate(matrix):
        for col, piece in enumerate(rank):
            if piece != '.':
                label(col + 2, row, f"{'abcdefgh'[col]}{8 - row} {piece}")
    columns = {name: col for col, name in CAPTURE_COLUMNS.items()}
    for slot in slots:
        if slot['state'] != 'reserved':
            suffix = '+' if slot['state'] == 'occupied' else ''
            label(columns[slot['slot']], 8 - slot['rank'], f"{slot['slot']} {slot['rank']}{suffix}")
