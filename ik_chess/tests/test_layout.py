"""Layout tests (no MuJoCo): board_model round trip, tray/board overlaps, per-robot labelling.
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
        L = layout_for(0.057, "long", two_robots=True, robot_white=white)
        for k in (0, 1):
            L2 = Layout.from_board_model(L.to_board_model(k), L.robots[k][:2], L.robots[k][2])
            for sq in ("a1", "h1", "a8", "e4"):
                assert np.allclose(L.square_xy(sq), L2.square_xy(sq), atol=1e-9), (white, k, sq)


def test_no_overlaps():
    for sq in (0.046, 0.050, 0.057):          # the long arm's board range (simtest ARM_SQUARES)
        L = layout_for(sq, "long", two_robots=True)
        half = 4 * sq + L.border
        board = (L.center[0], L.center[1], half, half)
        trays = L.tray_rects()
        assert not any(_rects_overlap(t, board) for t in trays)
        for i, a in enumerate(trays):
            for b in trays[i + 1:]:
                assert not _rects_overlap(a, b)


def test_pan_axis_clear_of_slab():
    L = layout_for(0.057, "long")
    slab_edge_y = L.center[1] - 4 * L.square - L.border
    assert slab_edge_y - L.robot_pan_axis(0)[1] >= 0.040       # pan housing radius ~ 40 mm


def test_robot_colours():
    L = layout_for(0.057, "long", two_robots=True)
    assert L.robot_of_color(False) == 0 and L.robot_of_color(True) == 1
    assert L.spare_slot(True)[0] == 1 and L.spare_slot(False)[0] == 0


def test_border_clearance_and_trays_outside_border():
    for border in (0.015, 0.025, 0.05):
        for arm, sq in (("short", 0.03), ("long", 0.057)):
            L = layout_for(sq, arm, border=border)
            outer_near = L.center[1] - 4 * sq - border
            assert outer_near - L.robot_pan_axis(0)[1] >= 0.049 - 1e-9 + 0.0, (arm, border) if False else (arm, border)       # pan housing clear of the OUTER edge
            for t in L.tray_rects():
                assert abs(t[0]) - t[2] >= 4 * sq + border - 1e-9                    # trays start outside the border
