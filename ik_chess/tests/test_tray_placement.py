"""Graveyard trays and spare queens must never land on a board, a clock or another board's trays, wherever the board stands in the world (simul rail, issue #202 / cb-5in4).

Bug: Layout._tray_local put the tray columns at x = side * (tray_x_in + ...) in WORLD x, i.e. only correct when the board centre is at x = 0. The simul-rail R layout puts board 1 at x = 931 mm: its
black spare queen (tray slot 0) landed on d1 and every move at that board failed ("invariant (d): d1: logical Q, physical b_Q_1").
"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402

SQ = 0.057


def r_board(cx, white=True):
    """The simul R layout's board at world x = cx: robot abeam of the board centre at y = 0.1212 (pan axis y = 0.16), board centre y = 0.488, board yaw 180 (robot white) or 0."""
    L = layout_for(SQ, "ext:140,150", border=0.025, robot_white=white, piece_set="fide_c02")
    return L.with_(center=(cx, 0.488), yaw_deg=180.0 if white else 0.0, robots=((cx, 0.1212, 0.0),), arm_raise=0.0826, board_thick=0.020, tray_gap=0.6,
                   clock_center=(cx + 0.288, 0.333), clock_yaw_deg=90.0)


def board_rect(L):
    hw = 4 * L.square + L.border
    c = np.asarray(L.center, float)
    return c[0] - hw, c[0] + hw, c[1] - hw, c[1] + hw


@pytest.mark.parametrize("cx", [0.0, 0.303, 0.931, 1.543, 2.1])
@pytest.mark.parametrize("white", [True, False])
def test_tray_slots_are_off_the_board_and_the_clock(cx, white):
    L = r_board(cx, white)
    x0, x1, y0, y1 = board_rect(L)
    m = 0.5 * L.square + 0.005
    cl = np.asarray(L.clock_center, float)
    for k in range(len(L.robots)):
        for i, s in enumerate(L.tray_slots(k)):
            on_board = x0 - m < s[0] < x1 + m and y0 - m < s[1] < y1 + m
            assert not on_board, f"tray slot {i} of robot {k} at ({s[0]:.3f}, {s[1]:.3f}) lies on the board (x {x0:.3f}..{x1:.3f}, y {y0:.3f}..{y1:.3f}), cx {cx}"
            assert np.hypot(s[0] - cl[0], s[1] - cl[1]) > 0.08, f"tray slot {i} on the clock"
    for k in range(len(L.robots)):
        for (rx, ry, hx, hy) in L.tray_rects():
            assert not (x0 - 0.001 < rx + hx and rx - hx < x1 + 0.001 and y0 - 0.001 < ry + hy and ry - hy < y1 + 0.001), f"tray block at ({rx:.3f}, {ry:.3f}) overlaps the board"


def test_tray_is_beside_its_own_board_wherever_it_stands():
    """The trays keep the same offset from the board centre at every x (translation invariance)."""
    a = r_board(0.0)
    for cx in (0.303, 0.931, 1.8):
        b = r_board(cx)
        da = np.array([s[:2] for s in a.tray_slots(0)]) - np.asarray(a.center)
        db = np.array([s[:2] for s in b.tray_slots(0)]) - np.asarray(b.center)
        assert np.allclose(da, db, atol=1e-9), f"the trays moved relative to the board at cx {cx}"
