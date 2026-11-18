"""Layout tests (no MuJoCo): board_model round trip, tray/clock/board overlaps, per-robot labelling.
Run: python -m pytest ik_chess/tests -q   (from ik_chess/)"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import Layout, layout_for  # noqa: E402


def _rects_overlap(a, b):
    return abs(a[0] - b[0]) < a[2] + b[2] and abs(a[1] - b[1]) < a[3] + b[3]


def test_board_model_roundtrip_both_colours():
    for white in (False, True):
        L = layout_for(0.04, "extended", two_robots=True, robot_white=white)
        for k in (0, 1):
            L2 = Layout.from_board_model(L.to_board_model(k), L.robots[k][:2], L.robots[k][2])
            for sq in ("a1", "h1", "a8", "e4"):
                assert np.allclose(L.square_xy(sq), L2.square_xy(sq), atol=1e-9), (white, k, sq)


def test_no_overlaps():
    for sq in (0.0309, 0.035, 0.04):
        L = layout_for(sq, "extended", two_robots=True)
        half = 4 * sq + L.border
        board = (L.center[0], L.center[1], half, half)
        cs = L.clock_size
        clock = (L.clock_center[0], L.clock_center[1], cs[0] / 2, cs[1] / 2)
        trays = L.tray_rects()
        assert not any(_rects_overlap(t, board) for t in trays)
        assert not any(_rects_overlap(t, clock) for t in trays), sq
        for i, a in enumerate(trays):
            for b in trays[i + 1:]:
                assert not _rects_overlap(a, b)


def test_pan_axis_clear_of_slab():
    L = layout_for(0.04, "extended")
    slab_edge_y = L.center[1] - 4 * L.square - L.border
    assert slab_edge_y - L.robot_pan_axis(0)[1] >= 0.040       # pan housing radius ~ 40 mm


def test_robot_colours():
    L = layout_for(0.04, "extended", two_robots=True)
    assert L.robot_of_color(False) == 0 and L.robot_of_color(True) == 1
    assert L.spare_slot(True)[0] == 1 and L.spare_slot(False)[0] == 0
