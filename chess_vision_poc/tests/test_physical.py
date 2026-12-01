import cv2
import numpy as np
import pytest

from chess_vision.physical import PaperBoardDetector
from chess_vision.vision import CELL


@pytest.fixture
def tagged_board():
    margin = 24
    board = np.full((8 * CELL + 2 * margin, 12 * CELL + 2 * margin, 3), 255, np.uint8)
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
