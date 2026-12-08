"""#559: the wooden set's 81 mm queen and 73 mm king on the far squares of the 42 mm rig board. test_wooden_set_559 checks every square's grasp / transport heights by IK alone; here the full queen move (pick, carry, place, retreat) is
planned on the twin from each corner, g1 and the two d-file ends, the squares where the taller carry heights bite first (the far rank, the corners nearest the arm's base).
A square that does not plan is a finding for #559: it is reported by the failing parameter, not hidden. Run from ik_chess/: python -m pytest real/tests/test_wooden_set_corners_559.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")

import chess
import numpy as np
import pytest

from real.tests.test_wooden_set_559 import make_twin

MOVES = [("queen", m) for m in ("a1a2", "g1g2", "h1h2", "a8a7", "h8h7", "d1d2", "d8d7")] + [("king", m) for m in ("g1g2", "h1h2", "h8h7")]


@pytest.fixture(scope="module")
def tw():
    return make_twin()


@pytest.mark.parametrize("piece,uci", MOVES)
def test_a_lone_wooden_piece_moves_one_square_from(piece, uci, tw):
    mv = chess.Move.from_uci(uci)
    b = chess.Board(None)
    b.set_piece_at(mv.from_square, chess.Piece(chess.QUEEN if piece == "queen" else chess.KING, chess.BLACK))
    b.set_piece_at(chess.E4, chess.Piece(chess.KING, chess.WHITE))     # kings far from every tested square (a board needs them; the planner does not care which)
    if piece == "queen":
        b.set_piece_at(chess.E5, chess.Piece(chess.KING, chess.BLACK))
    b.turn = chess.BLACK
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    assert lh.ok, lh.why
    p = tw.plan_move(b, mv, np.asarray(lh.traj[-1], float), None)
    assert p.ok, p.why
    assert [k for k, _ in p.result.timeline][:3] == ["pick_start", "grasped", "released"], p.result.timeline


# ---- #568: go_home's height floor only counts arm points over the board slab; pieces standing in the capture trays were not protected ----
TRAY_MOVES = [("queen", "a8a7"), ("queen", "h8h7"), ("queen", "d8d7"), ("king", "h8h7")]
from ik_chess.motion import PREF_CLEAR  # noqa: E402

TRAY_MARGIN = PREF_CLEAR                   # m (5 mm): the tier go_home reports choosing ("tier 5.0 mm") - the clearance it promises must hold when the move RUNS, to a tray piece too


def _watch_tray_clearance(tw):
    """Per-tick smallest arm-to-piece distance (m) to every piece standing in a capture tray, over everything the twin simulates. Measured on a private copy of the data (a measurement on the
    live data changes what the planner's hooks read, #261)."""
    import mujoco
    w, cl = tw.w, tw.mo.cl
    m, d2, ft = w.m, mujoco.MjData(w.m), np.zeros(6)
    arm = [int(g) for g in cl.arm_g]
    best = {}

    def hook(s):
        trays = [n for n in w.names if w.where.get(n, ("",))[0] == "tray"]
        site = w.d.site_xpos[tw.mo.rb["site"]]
        near = [n for n in trays if np.linalg.norm(w.pos(n)[:2] - site[:2]) < 0.25]
        if not near:
            return
        mujoco.mj_copyData(d2, m, w.d)
        mujoco.mj_kinematics(m, d2)
        for n in near:
            for g2 in cl.piece_g[n]:
                for g1 in arm:
                    dist = mujoco.mj_geomDistance(m, d2, g1, int(g2), 0.05, ft)
                    if dist < best.get(n, (1.0,))[0]:
                        best[n] = (float(dist), float(w.d.time), m.geom(g1).name or m.body(int(m.geom_bodyid[g1])).name)
    tw.srv.hooks.append(hook)
    return best, hook


@pytest.mark.parametrize("piece,uci", TRAY_MOVES)
def test_go_home_keeps_the_planner_margin_to_every_tray_piece(piece, uci, tw):
    mv = chess.Move.from_uci(uci)
    b = chess.Board(None)
    b.set_piece_at(mv.from_square, chess.Piece(chess.QUEEN if piece == "queen" else chess.KING, chess.BLACK))
    b.set_piece_at(chess.E4, chess.Piece(chess.KING, chess.WHITE))
    if piece == "queen":
        b.set_piece_at(chess.E5, chess.Piece(chess.KING, chess.BLACK))
    b.turn = chess.BLACK
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    assert lh.ok, lh.why
    best, hook = _watch_tray_clearance(tw)
    log, old_log, tw.player.strict_touch = [], tw.mo.log, True            # strict: a move in which any arm geom touches a piece it is not handling fails ('touch'), even when the piece moved less than 5 mm
    tw.mo.log = lambda *a: log.append(" ".join(str(x) for x in a))
    try:
        p = tw.plan_move(b, mv, np.asarray(lh.traj[-1], float), None)
    finally:
        tw.srv.hooks.remove(hook)
        tw.mo.log, tw.player.strict_touch = old_log, False
    homes = [l for l in log if l.startswith("go_home: candidate")]
    print("TRAYTEST", uci, "go_home:", *homes, sep="\n  ")
    assert homes and all("predicted executed clearance" in l for l in homes), homes          # the choice was made on the predicted executed path
    assert best, "no tray piece came within 25 cm of the TCP: the test measured nothing"
    worst = min(best.items(), key=lambda kv: kv[1][0])
    assert worst[1][0] >= TRAY_MARGIN, f"{uci}: the arm came within {worst[1][0] * 1000:.2f} mm of tray piece {worst[0]} (geom {worst[1][2]}, t={worst[1][1]:.2f} s); go_home promised {TRAY_MARGIN * 1000:.1f} mm. All: " + ", ".join(f"{n} {d * 1000:.2f} mm" for n, (d, _, _) in best.items())
    assert p.ok, p.why
