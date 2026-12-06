"""Rail planner, STATION mode (user rule 2026-11-25: "I do not want the simul chess robot to move along the slider to make its moves; ideally a fixed position, moving from the centre"): the carriage parks at the board's centre station BEFORE a move and NEVER moves during it; the arm makes the whole move from there, and a square the arm cannot reach from the station is REFUSED with an UNREACHABLE_FROM_STATION reason (never silently served by the rail). Issue #220, docs/SIMUL_RAIL.md layout B.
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


def play(uci, fen=chess.STARTING_FEN, rail=True, record=False):
    L = b_layout(rail)
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    b = chess.Board(fen)
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    xs = []
    if rail and record:
        radr = mo.rb["rail"]["qadr"]
        mo.srv.hooks.append(lambda srv: xs.append(float(w.d.qpos[radr])))
    r = pl.play(b, chess.Move.from_uci(uci))
    if record:
        return r, w, mo, xs
    return r, w


def test_fixed_base_cannot_serve_a_cross_pair_move():
    r, w = play("g1f3", rail=False)
    assert not r.ok and r.phase == "plan_grasp", (r.ok, r.phase, r.why)


@pytest.mark.parametrize("uci", ["g1f3", "h2h4"])
def test_a_move_the_station_cannot_reach_is_refused_with_a_reason_and_the_carriage_stays(uci):
    """g1f3 (g1) and h2h4 (h2, h4) are outside the arm's reach from the board's centre station (see the reach finding below): refused, never silently served by the rail."""
    r, w, mo, xs = play(uci, rail=True, record=True)
    assert not r.ok and r.phase == "plan_grasp", (uci, r.ok, r.phase, r.why)
    assert "UNREACHABLE_FROM_STATION" in str(r.why) and "the carriage does not move during a move" in str(r.why), r.why
    assert xs and max(xs) - min(xs) == 0.0 and abs(xs[0] - mo.rail_station()) < 1e-9, (min(xs), max(xs))


@pytest.mark.parametrize("uci", ["e2e4", "a2a4", "b1c3"])
def test_the_arm_serves_a_reachable_move_from_the_station_and_the_carriage_never_moves(uci):
    """The carriage position is IDENTICAL on every tick of the move (the rail is only for hops between boards)."""
    r, w, mo, xs = play(uci, rail=True, record=True)
    assert r.ok, (uci, r.phase, r.why)
    assert r.err_mm < 5.0, r.err_mm
    assert len(xs) > 100, "the move should span many ticks"
    assert max(xs) - min(xs) == 0.0 and abs(xs[0] - mo.rail_station()) < 1e-9, (min(xs), max(xs), mo.rail_station())


def test_reach_finding_from_the_centre_station():
    """FINDING (reach requirement): from the board's centre station the arm cannot grasp these 14 squares within 15 degrees of tilt: the whole h file but h8, g1-g5, f1, f2. Moves touching them are
    refused. When the station or the arm changes and a square becomes reachable, update this set."""
    from ik_chess.reach import check_reach
    L = b_layout(True)
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    b = chess.Board()
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    w.set_rail(0, mo.rail_station())
    rep = check_reach(w, 0, max_tilt=15.0)
    assert sorted(s for s, _ in rep["bad"]) == sorted(["f1", "f2", "g1", "g2", "g3", "g4", "g5", "h1", "h2", "h3", "h4", "h5", "h6", "h7"]), rep["bad"]
