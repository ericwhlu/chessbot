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
        self.pieces = Detector(center_silhouettes=True)

    def detect(self, frame):
        """Return the report and annotated full layout from a BGR frame."""
        if frame is None or frame.ndim != 3 or frame.shape[2] != 3 or frame.dtype != np.uint8:
            raise ValueError("Expected an 8-bit color camera image.")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.tags.detectMarkers(gray)
        centers = {}
        if ids is not None:
            for tag_id, quad in zip(ids.ravel(), corners):
                if tag_id in TAG_IDS:
                    if tag_id in centers:
                        raise ValueError("Duplicate board tag IDs in view. Use one tagged board.")
                    points = quad.reshape(4, 2)
                    # The diagonals meet at the projected center even in perspective.
                    homogeneous = np.column_stack((points, np.ones(4)))
                    diagonal_a = np.cross(homogeneous[0], homogeneous[2])
                    diagonal_b = np.cross(homogeneous[1], homogeneous[3])
                    center = np.cross(diagonal_a, diagonal_b)
                    if abs(center[2]) < 1e-6 or cv2.contourArea(points) < 225:
                        raise ValueError("Corner tag too small or unclear. Move closer and focus the camera.")
                    centers[tag_id] = center[:2] / center[2]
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

        if np.array_equal(frame[:, :, 0], frame[:, :, 1]) and np.array_equal(frame[:, :, 1], frame[:, :, 2]):
            raise ValueError("A color image is required to identify orange prints.")
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        foreground = cv2.inRange(hsv, (3, 85, 55), (32, 255, 255))
        # The existing matcher treats bright silhouettes on neutral gray as one side.
        neutral = np.where(foreground > 0, 245, 128).astype(np.uint8)
        rgb = cv2.cvtColor(neutral, cv2.COLOR_GRAY2RGB)

        transform = cv2.getPerspectiveTransform(layout, LAYOUT_PIXELS)
        size = (12 * CELL, 8 * CELL)
        layout_mask = cv2.warpPerspective(foreground, transform, size)
        debug = cv2.warpPerspective(frame, transform, size)
        quality = check_playing_grid(debug)
        result = self.pieces.detect(rgb, calibration)
        # The edge of the paper can expose one or two pixels of the wooden table.
        layout_mask[:2, :] = layout_mask[-2:, :] = 0
        layout_mask[:, :2] = layout_mask[:, -2:] = 0
        gray_layout = cv2.cvtColor(debug, cv2.COLOR_BGR2GRAY)
        slots = read_capture_slots(layout_mask, gray_layout)
        warnings = result['warnings']
        if quality['unclear_squares']:
            warnings.append('Check the board surface or lighting at ' + ', '.join(quality['unclear_squares']))
        for row in range(8):
            for col in range(8):
                cell = layout_mask[row*CELL:(row+1)*CELL, (col+2)*CELL:(col+3)*CELL]
                surface = gray_layout[row*CELL:(row+1)*CELL, (col+2)*CELL:(col+3)*CELL]
                state = foreground_state(cell)
                if state == 'free' and unexpected_object(surface):
                    warnings.append(f"{'abcdefgh'[col]}{8-row}: possible obstruction or unrecognized piece color")
                if state == 'uncertain':
                    warnings.append(f"{'abcdefgh'[col]}{8-row}: partial, oversized or off-center orange shape")
        for slot in slots:
            if slot['state'] == 'uncertain':
                warnings.append(f"{slot['slot']} rank {slot['rank']}: unclear capture slot")
        result['status'] = 'review' if warnings else 'read'
        result['quality'] = quality
        result['color_convention'] = 'Orange pieces use uppercase symbols. Only orange is recognized.'
        result.update(calibration=calibration, tag_centers=tag_centers.tolist(),
                      layout_corners=layout.tolist(), capture_slots=slots)
        draw_layout(debug, result['matrix'], slots)
        return result, debug, layout_mask


def check_playing_grid(layout):
    gray = cv2.cvtColor(layout, cv2.COLOR_BGR2GRAY)
    # Sample the four corners of each playing square, outside normal piece bases.
    samples = []
    for row in range(8):
        for col in range(2, 10):
            cell = gray[row*CELL:(row+1)*CELL, col*CELL:(col+1)*CELL]
            patches = [cell[y:y+4, x:x+4] for x in (4, CELL-8) for y in (4, CELL-8)]
            samples.append(float(np.median(patches)))
    samples = np.array(samples).reshape(8, 8)
    light = np.indices((8, 8)).sum(axis=0) % 2 == 0
    bright, dark = np.median(samples[light]), np.median(samples[~light])
    if bright - dark < 45:
        raise ValueError("Checkerboard contrast is too low. Check lighting, focus and printed tile alignment.")
    mismatch = (samples > (bright + dark) / 2) != light
    unclear = [f"{'abcdefgh'[col]}{8-row}" for row, col in zip(*np.where(mismatch))]
    if len(unclear) > 8:
        raise ValueError("Grid does not line up with the tags. Flatten the board and clear the camera view.")
    return {'grid_contrast': round(float(bright-dark), 1), 'unclear_squares': unclear}


def foreground_state(cell):
    pixels = cell > 127
    count = np.count_nonzero(pixels)
    if count < 18:
        return 'free'
    # Pieces straddling a boundary or large obstructions need another look.
    if count <= 70 or count > .72 * CELL**2:
        return 'uncertain'
    if max(pixels[0].sum(), pixels[-1].sum(), pixels[:, 0].sum(), pixels[:, -1].sum()) > CELL // 4:
        return 'uncertain'
    return 'occupied'


def unexpected_object(gray):
    # Compare the interior with its own square background, which can be light or dark.
    corners = [gray[y:y+4, x:x+4] for x in (4, CELL-8) for y in (4, CELL-8)]
    difference = np.abs(gray[4:-4, 4:-4].astype(float) - np.median(corners))
    return np.count_nonzero(difference > 55) > .12 * CELL**2


def read_capture_slots(mask, gray_layout):
    slots = []
    for column, label in CAPTURE_COLUMNS.items():
        for row in range(8):
            if (row, column) in RESERVED_CELLS:
                state = 'reserved'
            else:
                x, y = column * CELL, row * CELL
                state = foreground_state(mask[y:y + CELL, x:x + CELL])
                if state == 'free' and unexpected_object(gray_layout[y:y + CELL, x:x + CELL]):
                    state = 'uncertain'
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
            suffix = {'occupied': '+', 'uncertain': '?', 'free': ''}[slot['state']]
            label(columns[slot['slot']], 8 - slot['rank'], f"{slot['slot']} {slot['rank']}{suffix}")
