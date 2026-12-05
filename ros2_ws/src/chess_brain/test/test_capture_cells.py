"""Captured pieces into the capture cells of the printed 12 x 8 sheet (``discard_layout:=cells``)."""

import math

import pytest

from chess_brain.arm_adapter import plan_grips, run_command
from chess_brain.board_frame import BoardFrame, Locations, capture_cells
from chess_brain.board_params import BOARD_PARAMETERS, locations_from_parameters

S = 0.04
CELLS = capture_cells(S)
TAGS = {(-1.5 * S, 0.5 * S), (-1.5 * S, 7.5 * S), (9.5 * S, 0.5 * S), (9.5 * S, 7.5 * S)}


def near(a, b):
    return math.isclose(a[0], b[0], abs_tol=1e-9) and math.isclose(a[1], b[1], abs_tol=1e-9)


def test_28_cells_none_twice_none_on_a_tag_none_on_the_board():
    assert len(CELLS) == 28
    assert len({(round(x, 6), round(y, 6)) for x, y in CELLS}) == 28
    for x, y in CELLS:
        assert not any(near((x, y), tag) for tag in TAGS)
        assert x < 0.0 or x > 8 * S                        # beside the playing area, not on it
        assert any(math.isclose(x, c * S, abs_tol=1e-9) for c in (-1.5, -0.5, 8.5, 9.5))
        assert any(math.isclose(y, (row + 0.5) * S, abs_tol=1e-9) for row in range(8))


def test_the_a_file_side_is_filled_first_and_the_cells_beside_a_tag_last():
    a_side, h_side = CELLS[:14], CELLS[14:]
    assert all(x < 0.0 for x, _ in a_side) and all(x > 8 * S for x, _ in h_side)
    assert near(a_side[0], (-0.06, 0.10)) and near(a_side[3], (-0.06, 0.22))      # outer column, ranks 3-6
    assert near(a_side[4], (-0.02, 0.06)) and near(a_side[9], (-0.02, 0.26))      # inner column, ranks 2-7

    def beside_a_tag(cell):
        return any(math.isclose(math.hypot(cell[0] - t[0], cell[1] - t[1]), S, abs_tol=1e-9) for t in TAGS)

    for side in (a_side, h_side):
        assert [beside_a_tag(c) for c in side] == [False] * 10 + [True] * 4


def test_the_h_file_side_mirrors_the_a_file_side():
    for (ax, ay), (hx, hy) in zip(CELLS[:14], CELLS[14:]):
        assert math.isclose(ax + hx, 8 * S, abs_tol=1e-9) and math.isclose(ay, hy, abs_tol=1e-9)


def test_cells_scale_with_the_square():
    assert near(capture_cells(0.05)[0], (-0.075, 0.125))


def bench():
    frame = BoardFrame(origin_x=0.4774, origin_y=-0.16, yaw=math.radians(90.0), surface_z=-0.045, square=S)
    return Locations(frame=frame, discard_cells=CELLS)


def test_locations_hand_out_the_cells_in_order():
    locations = bench()
    assert locations.discard_capacity == 28 and Locations().discard_capacity is None
    assert near(locations.board_xy("DISCARD"), CELLS[0])
    x, y, z = locations.place_xyz("DISCARD")
    assert (round(x, 4), round(y, 4), round(z, 4)) == (0.3774, -0.22, -0.045)   # beside a3, on the sheet
    locations.commit_discard()
    assert near(locations.board_xy("DISCARD"), CELLS[1])
    assert near(locations.board_xy("DISCARD", discard_offset=1), CELLS[2])
    locations.reset()
    assert near(locations.board_xy("DISCARD"), CELLS[0])


def test_the_default_layout_is_unchanged():
    locations = Locations()
    assert locations.discard_slot_board_xy(0) == (-0.075, 0.025)
    assert locations.discard_slot_board_xy(9) == pytest.approx((-0.125, 0.075))


def test_a_capture_goes_into_the_next_free_cell_and_a_full_sheet_rejects_the_command():
    locations = bench()
    seen = []

    def executor(pick, place, info):
        seen.append((info["pick"], info["place"], place))
        return None

    capture = {"id": 1, "move": "d7b5", "actions": [{"pick": "b5", "place": "DISCARD"}, {"pick": "d7", "place": "b5"}]}
    assert run_command(capture, locations, executor)["status"] == "ok"
    assert locations.discarded == 1
    assert seen[0][2] == pytest.approx(locations.discard_slot_xyz(0))
    assert run_command(dict(capture, id=2), locations, executor)["status"] == "ok"
    assert seen[2][2] == pytest.approx(locations.discard_slot_xyz(1))

    locations.discarded = 28
    reply = run_command(dict(capture, id=3), locations, executor)
    assert reply["status"] == "failed" and "no free capture cell" in reply["reason"]
    assert len(seen) == 4                                  # nothing was moved by the rejected command


def test_filled_cells_are_obstacles_for_the_grip_direction():
    locations = bench()
    locations.discarded = 4                                # the outer column's ranks 3-6 are filled
    payload = {"actions": [{"pick": "b5", "place": "DISCARD"}], "occupied": ["a2", "a3", "b5"]}
    (_, _, clearance), = plan_grips(payload, locations)
    assert clearance > 0.0                                 # a direction exists that touches nothing


class FakeNode:
    def __init__(self, **values):
        self.values = dict(BOARD_PARAMETERS, **values)

    def get_parameter(self, name):
        return type("P", (), {"value": self.values[name]})()


def test_the_parameter_chooses_the_layout():
    assert locations_from_parameters(FakeNode()).discard_capacity is None
    cells = locations_from_parameters(FakeNode(discard_layout="cells", square_size=S))
    assert cells.discard_capacity == 28 and near(cells.discard_slot_board_xy(0), CELLS[0])
    with pytest.raises(ValueError):
        locations_from_parameters(FakeNode(discard_layout="heap"))
