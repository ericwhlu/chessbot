import cv2
import numpy as np
import pytest

from chess_vision.physical import PaperBoardDetector
from chess_vision.vision import CELL


@pytest.fixture
def tagged_board():
    margin = 24
    board = np.full((8 * CELL + 2 * margin, 12 * CELL + 2 * margin, 3), 255, np.uint8)
    for row in range(8):
        for col in range(8):
            if (row + col) % 2:
                x, y = margin + (col + 2) * CELL, margin + row * CELL
                board[y:y + CELL, x:x + CELL] = 25
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for tag_id, (row, col) in enumerate(((0, 0), (0, 11), (7, 11), (7, 0))):
        y = margin + row * CELL + 4
        x = margin + col * CELL + 4
        marker = cv2.aruco.generateImageMarker(dictionary, tag_id, CELL - 8)
        board[y:y + CELL - 8, x:x + CELL - 8] = marker[:, :, None]
    for row, col in ((3, 1), (6, 10)):
        x, y = margin + col * CELL + CELL // 2, margin + row * CELL + CELL // 2
        cv2.circle(board, (x, y), 15, (8, 117, 245), -1)
    return board


@pytest.mark.parametrize('rotate', [False, True])
def test_slots_and_fen_stay_in_board_coordinates(tagged_board, rotate):
    frame = cv2.rotate(tagged_board, cv2.ROTATE_180) if rotate else tagged_board
    result, debug, mask = PaperBoardDetector().detect(frame)
    assert result['placement_fen'] == '8/8/8/8/8/8/8/8'
    slots = {(s['slot'], s['rank']): s['state'] for s in result['capture_slots']}
    assert {key for key, state in slots.items() if state == 'occupied'} == {('L1', 5), ('R1', 2)}
    assert {key for key, state in slots.items() if state == 'reserved'} == {
        ('L2', 1), ('L2', 8), ('R2', 1), ('R2', 8),
    }
    assert list(slots.values()).count('free') == 26
    assert debug.shape[:2] == mask.shape == (8 * CELL, 12 * CELL)


def test_missing_tag_aborts_scan(tagged_board):
    tagged_board[:CELL + 24, :CELL + 24] = 255
    with pytest.raises(ValueError, match=r'AprilTags missing: \[0\]'):
        PaperBoardDetector().detect(tagged_board)


def test_capture_obstruction_and_tag_only_layout(tagged_board):
    detector = PaperBoardDetector()
    # Blue piece in a white capture slot and a black object on a light playing square.
    cv2.circle(tagged_board, (24 + CELL + 24, 48), 15, (180, 25, 16), -1)
    cv2.circle(tagged_board, (24 + 2 * CELL + 24, 48), 15, (10, 10, 10), -1)
    result, _, _ = detector.detect(tagged_board)
    assert result['status'] == 'review'
    assert any('a8' in w for w in result['warnings'])
    assert any(s == {'slot': 'L1', 'rank': 8, 'state': 'uncertain'} for s in result['capture_slots'])
    tagged_board[24:24 + 8 * CELL, 24 + 2 * CELL:24 + 10 * CELL] = 170
    with pytest.raises(ValueError, match='contrast'):
        detector.detect(tagged_board)


def test_moving_piece_invalidates_burst(tagged_board):
    from chess_vision.camera import stable_scan
    detector = PaperBoardDetector()
    stable_scan(detector, [tagged_board] * 3)
    changed = tagged_board.copy()
    cv2.circle(changed, (24 + 6 * CELL + 24, 24 + 4 * CELL + 24), 15, (8, 117, 245), -1)
    with pytest.raises(ValueError, match='changed between frames'):
        stable_scan(detector, [tagged_board, changed, changed])


def test_public_scanner_reads_pixels_and_checks_uploads(tagged_board):
    from chess_vision.app import create_app
    client = create_app().test_client()
    assert client.get('/camera').status_code == 200
    encoded = cv2.imencode('.png', tagged_board)[1].tobytes()
    response = client.post('/api/physical-scan', data=encoded, content_type='image/png')
    result = response.get_json()
    assert response.status_code == 200 and result['status'] == 'read'
    assert not response.headers.get('Set-Cookie')
    assert result['debug_image'].startswith('data:image/png;base64,')
    assert len(result['capture_slots']) == 32
    assert client.post('/api/physical-scan', data=b'abc').status_code == 415
    for raw in (encoded[:29], encoded[:16] + (99999).to_bytes(4, 'big') + encoded[20:]):
        assert client.post('/api/physical-scan', data=raw, content_type='image/png').status_code == 400
