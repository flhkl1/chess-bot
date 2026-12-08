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
    """Per-tick smallest arm-to-piece distance (m) to every piece standing in a capture tray, over everything the twin simulates, kept twice: over the whole move (`best`), and over the way home only
    (`home`: from the planner's own 'released' phase mark in `mo.ev`, the same marks the move's timeline reports). Measured on a private copy of the data (a measurement on the live data changes what
    the planner's hooks read, #261)."""
    import mujoco
    w, cl = tw.w, tw.mo.cl
    m, d2, ft = w.m, mujoco.MjData(w.m), np.zeros(6)
    arm = [int(g) for g in cl.arm_g]
    best, home = {}, {}

    def hook(s):
        trays = [n for n in w.names if w.where.get(n, ("",))[0] == "tray"]
        site = w.d.site_xpos[tw.mo.rb["site"]]
        near = [n for n in trays if np.linalg.norm(w.pos(n)[:2] - site[:2]) < 0.25]
        if not near:
            return
        t_rel = next((t for a_, t in tw.mo.ev if a_ == "released"), None)
        mujoco.mj_copyData(d2, m, w.d)
        mujoco.mj_kinematics(m, d2)
        for n in near:
            for g2 in cl.piece_g[n]:
                for g1 in arm:
                    dist = mujoco.mj_geomDistance(m, d2, g1, int(g2), 0.05, ft)
                    rec = (float(dist), float(tw.srv.t), m.geom(g1).name or m.body(int(m.geom_bodyid[g1])).name)
                    for d_ in ((best, home) if t_rel is not None and tw.srv.t >= t_rel else (best,)):
                        if dist < d_.get(n, (1.0,))[0]:
                            d_[n] = rec
    tw.srv.hooks.append(hook)
    return best, home, hook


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
    best, home, hook = _watch_tray_clearance(tw)
    log, old_log, tw.player.strict_touch = [], tw.mo.log, True            # strict: a move in which any arm geom touches a piece it is not handling fails ('touch'), even when the piece moved less than 5 mm
    tw.mo.log = lambda *a: log.append(" ".join(str(x) for x in a))
    try:
        p = tw.plan_move(b, mv, np.asarray(lh.traj[-1], float), None)
    finally:
        tw.srv.hooks.remove(hook)
        tw.mo.log, tw.player.strict_touch = old_log, False
    homes = [l for l in log if l.startswith("go_home: candidate")]
    print("TRAYTEST", uci, "go_home:", *homes, sep="\n  ")
    assert best, "no tray piece came within 25 cm of the TCP: the test measured nothing"
    fmt = lambda d_: ", ".join(f"{n} {v[0] * 1000:.2f} mm (t={v[1]:.2f} s, {v[2]})" for n, v in sorted(d_.items()))
    marks = ", ".join(f"{a_} {t:.2f}" for a_, t in tw.mo.ev)
    print("TRAYTEST", uci, "phase marks (s):", marks)
    print("TRAYTEST", uci, "whole-move minimum per tray piece:", fmt(best))
    print("TRAYTEST", uci, "way-home minimum per tray piece:", fmt(home))
    assert home, f"{uci}: no tray piece within 25 cm of the TCP after the 'released' mark ({marks}): the test measured nothing"
    worst = min(home.items(), key=lambda kv: kv[1][0])
    assert worst[1][0] >= TRAY_MARGIN, f"{uci}: on the way home the arm came within {worst[1][0] * 1000:.2f} mm of tray piece {worst[0]} (geom {worst[1][2]}, t={worst[1][1]:.2f} s; marks: {marks}); go_home promised {TRAY_MARGIN * 1000:.1f} mm. Way home: {fmt(home)}. Whole move: {fmt(best)}"
    assert p.ok, p.why
    assert homes and all("predicted executed clearance" in l for l in homes), homes          # the choice was made on the predicted executed path


# ---- #568: go_home chooses on the PREDICTED executed path, per piece ----
def test_predicted_ok_is_per_piece():
    """A 0.5 mm graze of a piece the commanded path keeps far from is rejected while the just-placed piece sits at 1 mm; the placed piece alone gets the relative bar."""
    from ik_chess.motion import predicted_ok
    cmd = {"placed": 0.0010, "tray_queen": 0.0500}
    assert not predicted_ok(cmd, {"placed": 0.0009, "tray_queen": 0.0005}, PREF_CLEAR)          # the tray queen grazed at 0.5 mm: rejected, whatever the placed piece does
    assert predicted_ok(cmd, {"placed": 0.0004, "tray_queen": 0.0400}, PREF_CLEAR)              # the placed piece 0.6 mm closer than commanded but within the 0.7 mm tolerance: fine
    assert not predicted_ok(cmd, {"placed": 0.0001, "tray_queen": 0.0400}, PREF_CLEAR)          # ... 0.9 mm closer: not
    assert predicted_ok({}, {"far": 0.0060}, PREF_CLEAR)                                         # a piece the commanded path never came near: the tier itself is the bar
    assert not predicted_ok({}, {"far": 0.0040}, PREF_CLEAR)


@pytest.mark.parametrize("all_touch", [False, True])
def test_go_home_skips_a_candidate_predicted_to_touch(all_touch, tw, monkeypatch):
    """The first candidate's predicted path touches a bystander: go_home takes another one. When every candidate does, it logs the WARNING and still proceeds with the old choice (never stops)."""
    from ik_chess.motion import Skills
    real = getattr(Skills, "_predicted_min_dist", None)
    calls = []

    def fake(self, segs, q_start):
        calls.append(1)
        if all_touch or len(calls) == 1:
            return {"b_P_2": 0.05}, {"b_P_2": -0.001}
        return real(self, segs, q_start)
    monkeypatch.setattr(Skills, "_predicted_min_dist", fake, raising=False)          # raising=False: on code without the predicted check the test fails on BEHAVIOUR (go_home never asks), not on an AttributeError
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    assert lh.ok, lh.why
    log, old = [], tw.mo.log
    tw.mo.log = lambda *a: log.append(" ".join(str(x) for x in a))
    try:
        gh = tw.plan_go_home(np.asarray(lh.traj[-1], float), chess.Board(None))
    finally:
        tw.mo.log = old
    chosen = [l for l in log if l.startswith("go_home: candidate")]
    assert gh.ok and chosen, (gh.why, log)
    assert calls, "go_home never asked for a predicted executed path: it chooses on the commanded path only"
    warn = [l for l in log if "WARNING no candidate keeps the predicted executed path" in l]
    if all_touch:
        assert warn, chosen
        from ik_chess.motion import PRED_MAX
        assert len(calls) <= PRED_MAX + 1, f"{len(calls)} predictions: planning time is bounded at {PRED_MAX} candidates plus the old choice"
    else:
        assert not warn and not chosen[-1].startswith("go_home: candidate 0/"), chosen
