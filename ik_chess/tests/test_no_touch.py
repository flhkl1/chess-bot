"""The arm must never touch other pieces. (1) a re-centring of a crowded back-rank piece either finds a grasp that keeps 2.5 mm to the neighbours or leaves
the piece alone; either way no other piece moves more than 0.5 mm and the touch metric stays empty. (2) a normal move in the crowded start position touches nothing.
Run from ik_chess/: python -m pytest tests/test_no_touch.py -q"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _setup(seed=3):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=seed, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    return L, w, mos, pl, b


def _others_moved(w, before, allowed):
    return {n: round(float(np.linalg.norm(w.pos(n)[:2] - p0[:2]) * 1000), 2) for n, (p0, _t) in before.items() if n not in allowed and np.linalg.norm(w.pos(n)[:2] - p0[:2]) * 1000 > 0.5}


def test_crowded_recentre_skips_or_touches_nothing():
    L, w, mos, pl, b = _setup()
    name = pl.sq2name["d1"]                         # white queen between the king and the bishop, pawns in front
    w.put(name, w.pos(name)[:2] + np.array([0.0, 0.006]), 0.0)         # 6 mm off the centre toward the pawns
    before = w.snapshot()
    pl.rk, pl.mo = 1, mos[1]
    pl.events, pl.t_ply, pl.adjust_log, pl.ctx = [], 0.0, [], {}
    pl.touch, pl.handled = {}, set()
    est = dict(dx_mm=0.0, dy_mm=6.0, magnitude_mm=6.0, sigma_mm=1.0, conf=0.6)
    pl._recentre_one(name, "d1", est)
    mos[1].go_home()
    rec = pl.adjust_log[-1]
    assert not pl.touch, f"arm touched {pl.touch}"
    moved = _others_moved(w, before, {name})
    assert not moved, f"non-target pieces moved: {moved}"
    assert rec["adjusted"] or "no safe grasp" in rec.get("note", "") or "failed" in rec, rec


def test_normal_move_touches_nothing():
    L, w, mos, pl, b = _setup(seed=4)
    before = w.snapshot()
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci("e2e4"))
    assert r.ok, (r.phase, r.why)
    real = {k: v for k, v in r.touches.items() if v > 0}          # a zero count is the moved piece's own drag entry, not a touch
    assert not real, f"touches {real}"
    assert r.nontarget_max_disp_mm <= 0.5, r.nontarget_max_disp_mm


@pytest.mark.xfail(strict=True, reason="pawn e2e4 release drag 2.14 mm, pre-existing since <=98dad42a; owned by ik-release (remove this marker when fixed)")
def test_normal_move_does_not_drag_the_released_piece():
    L, w, mos, pl, b = _setup(seed=4)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci("e2e4"))
    assert r.ok, (r.phase, r.why)
    assert not r.drag, r.drag


def test_blocked_pick_refuses_and_touches_nothing():
    """A pick for which no heading can keep the neighbour clearance (nb_min = 2 m: impossible, every plan is blocked) must raise, not grasp.
    (The clearance model reports 1.0 m when nothing is within its 20 mm margin, so a limit like 50 mm can be met by an open position.)"""
    from ik_chess.motion import Fail
    L, w, mos, pl, b = _setup(seed=5)
    name = pl.sq2name["d1"]
    mo = mos[1]
    mo.nb_min = 2.0
    pl.rk, pl.mo = 1, mo
    pl.touch, pl.handled, pl.ctx = {}, set(), {}
    p0 = w.pos(name).copy()
    before = w.snapshot()
    refused = False
    try:
        mo.pick(name, w.pos(name)[:2])
    except Fail:
        refused = True
    finally:
        mo.nb_min = 0.0006
    assert refused, "a blocked pick went ahead"
    assert mo.held is None
    assert np.linalg.norm(w.pos(name) - p0) * 1000 < 0.5
    assert not pl.touch
    assert not _others_moved(w, before, set())
