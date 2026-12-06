"""Rail-aware pick and place (issue #220, docs/SIMUL_RAIL.md layout B): the arm base sits on a carriage that slides along the rail; the planner chooses a stop per pick / place square and hops between them with the piece in the gripper.
Layout B geometry: the arm faces ALONG the rail (+y), the board lies to its right (+x), ranks running away from the robot along +x, rank 1 nearest (white robot): board yaw 90.
A fixed base cannot serve a move whose squares are 2.5 and 1.5 files off the board's centre line (the pan would have to reach 138 degrees against the arm's +-110): g1f3 fails WITHOUT the rail axis (documents today's limit) and must pass WITH it.
Run from ik_chess/: python -m pytest tests/test_rail_planner.py -q   (each case builds a world: about 1.5 GB, run through dibs)"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

SQ, GAP, PY = 0.057, 0.100, 0.0388


def b_layout(rail: bool):
    L = layout_for(SQ, "ext:140,150", near_gap=GAP, border=0.025, piece_set="fide_c02", robot_white=True)
    L = L.with_(hinge_gap=0.0, board_thick=0.020, arm_raise=0.0826, tray_gap=0.6, yaw_deg=90.0, center=(GAP + 4 * SQ, PY), clock_center=(GAP + 4 * SQ, PY + 0.40), clock_yaw_deg=0.0)
    if rail:
        L = L.with_(rail_axis=(0.0, 1.0, -0.8, 0.8))          # the carriage slides along world +y, +-0.8 m from the base position
    return L


def play(uci, fen=chess.STARTING_FEN, rail=True):
    L = b_layout(rail)
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    b = chess.Board(fen)
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    r = pl.play(b, chess.Move.from_uci(uci))
    return r, w


def test_fixed_base_cannot_serve_a_cross_pair_move():
    r, w = play("g1f3", rail=False)
    assert not r.ok and r.phase == "plan_grasp", (r.ok, r.phase, r.why)


def test_rail_serves_a_cross_pair_move_and_moves_the_carriage():
    r, w = play("g1f3", rail=True)
    assert r.ok, (r.phase, r.why)
    assert r.err_mm < 5.0, r.err_mm
    xs = [e for e in getattr(r, "events", []) if "rail" in str(e)]
    assert w.rail_x(0) != 0.0 or xs, "the carriage never moved"


@pytest.mark.parametrize("uci", ["e2e4", "a2a4", "h2h4", "b1c3"])
def test_rail_serves_single_file_and_far_file_moves(uci):
    r, w = play(uci, rail=True)
    assert r.ok, (uci, r.phase, r.why)
