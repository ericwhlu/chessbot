"""The occupancy detector for the real board, on four webcam pictures of the lab bench (2026-12-04,
reduced to 1280 x 720): two with the arm folded at RETRACT (the whole board is seen), two with the
arm at WORK, where its gripper hangs over c8-f8."""

from pathlib import Path

import pytest

cv2 = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")

from chess_brain.tag_color_detector import DEFAULTS, _dark, detect, square_shares  # noqa: E402
from chess_brain.vision_adapter import run_occupancy_detector, wants_camera  # noqa: E402

FIXTURES = Path(__file__).parent / "fixtures" / "bench_2026-12-04"
NO_ARM_CHECK = {"config": {"occluded_fraction": 2.0}}


def picture(name):
    image = cv2.imread(str(FIXTURES / name))
    assert image is not None, name
    return image


START = sorted(f + r for r in "1278" for f in "abcdefgh")


def test_start_position_with_the_arm_at_retract():
    assert detect(picture("start_position_arm_at_retract.jpg")) == START


def test_after_e2e4_with_the_arm_at_retract():
    assert detect(picture("after_e4_arm_at_retract.jpg")) == sorted(set(START) - {"e2"} | {"e4"})


def test_two_pieces_on_an_otherwise_empty_board():
    assert detect(picture("rook_d5_pawn_a1_arm_at_work.jpg"), NO_ARM_CHECK) == ["a1", "d5"]


def test_start_position_both_colours_except_the_squares_under_the_gripper():
    found = set(detect(picture("start_position_arm_at_work.jpg"), NO_ARM_CHECK))
    assert found <= set(START)                  # nothing seen on an empty square
    assert {"d8", "e8"} <= set(START) - found <= {"c8", "d8", "e8", "f8"}   # under the gripper at WORK


def test_the_arm_over_the_board_makes_the_board_unreadable():
    assert detect(picture("start_position_arm_at_work.jpg")) is None
    assert detect(picture("rook_d5_pawn_a1_arm_at_work.jpg")) is None


def test_occupied_and_empty_squares_are_far_apart():
    shares, _, blobs, _ = square_shares(picture("start_position_arm_at_retract.jpg"))
    occupied = [v for n, v in shares.items() if n in START]
    empty = [v for n, v in shares.items() if n not in START]
    assert min(occupied) > 0.35 and max(empty) < 0.05
    assert max(blobs) < DEFAULTS["max_blob_mm2"]


def test_no_tags_no_answer():
    assert detect(np.full((720, 1280, 3), 200, dtype=np.uint8)) is None


def test_a_hand_sized_orange_blob_makes_the_board_unreadable():
    image = picture("rook_d5_pawn_a1_arm_at_work.jpg")
    cv2.circle(image, (640, 400), 60, (40, 120, 230), -1)     # BGR orange, about 90 mm across
    assert detect(image, NO_ARM_CHECK) is None


def test_it_fits_the_vision_adapter():
    assert wants_camera(detect)
    found, why = run_occupancy_detector(detect, picture("rook_d5_pawn_a1_arm_at_work.jpg"), NO_ARM_CHECK)
    assert (found, why) == (["a1", "d5"], "ok")


def test_a1_is_dark():
    assert _dark("a1") and _dark("h8") and not _dark("h1")
