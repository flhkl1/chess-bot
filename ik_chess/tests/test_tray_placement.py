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
        da, db = da[np.lexsort(da.T)], db[np.lexsort(db.T)]          # the nearest-first order has exact ties (left/right): compare as sets
        assert np.allclose(da, db, atol=1e-9), f"the trays moved relative to the board at cx {cx}"


def bwood_board(row, cx_board, sq, border, y_near, y_far, rail_x, white=True):
    """A B-wood board (docs/SIMUL_RAIL.md 3f): the robot sits on the seam (y = 0.6096) at rail coordinate rail_x with its base yawed -92.5 deg; the board is on its row, ranks away from the seam."""
    theta = -92.5
    fwd = np.array([-np.sin(np.deg2rad(theta)), np.cos(np.deg2rad(theta))])
    rx, ry = np.array([rail_x, 0.6096]) - 0.0388 * fwd
    byaw = (180.0 if row == 1 else 0.0) + (180.0 if white else 0.0)
    L = layout_for(sq, "ext:140,150", border=border, robot_white=white, piece_set="fide_c02")
    return L.with_(center=(cx_board, (y_near + y_far) / 2), yaw_deg=byaw, robots=((float(rx), float(ry), theta),), arm_raise=0.062, board_thick=0.020, tray_gap=0.6,
                   clock_center=(cx_board + sq * 4 + border + 0.065, 0.6096 + (-1 if row == 1 else 1) * 0.173), clock_yaw_deg=-90.0 if row == 1 else 90.0)


@pytest.mark.parametrize("args", [(1, 0.303, 0.060, 0.025, 0.5546, 0.0246, 0.303), (1, 1.548, 0.050, 0.030, 0.5546, 0.1246, 1.548), (2, 0.343, 0.057, 0.025, 0.6646, 1.1706, 0.343),
                                  (2, 1.939, 0.048, 0.025, 0.6646, 1.1006, 1.939)])
def test_bwood_boards_trays_are_off_the_board(args):
    L = bwood_board(*args)
    x0, x1, y0, y1 = board_rect(L)
    m = 0.5 * L.square
    for i, s in enumerate(L.tray_slots(0)):
        assert not (x0 - m < s[0] < x1 + m and y0 - m < s[1] < y1 + m), f"tray slot {i} at ({s[0]:.3f}, {s[1]:.3f}) on the board x {x0:.3f}..{x1:.3f} y {y0:.3f}..{y1:.3f}, args {args}"


def test_world_start_has_no_foreign_piece_on_a_playing_square():
    """Scene-build check at the simul's board 1 (x = 0.931 m): after setup the physical pieces on the board are exactly the 32 logical ones; the spare queens and the captured pieces are in the trays."""
    import chess
    from ik_chess.world import SimWorld
    L = r_board(0.931)
    w = SimWorld(L, seed=11, arm="ext:140,150", offset_frac=0.02)
    b = chess.Board()
    w.setup(b)
    x0, x1, y0, y1 = board_rect(L)
    on_board = [n for n in w.names if x0 < w.pos(n)[0] < x1 and y0 < w.pos(n)[1] < y1 and w.pos(n)[2] < L.board_top + 0.05]
    assert len(on_board) == 32, f"{len(on_board)} pieces on the board: {sorted(on_board)}"
    for spare in ("w_Q_1", "b_Q_1"):
        if spare in w.names:
            p = w.pos(spare)
            assert not (x0 < p[0] < x1 and y0 < p[1] < y1), f"spare {spare} on the board at {np.round(p, 3)}"
