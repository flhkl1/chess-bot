"""A knight grasp must tolerate a 4 mm error of the grasp target in every direction (real perception error: 1.3 mm median, 4.4 mm p95): the move succeeds
(no "jaw closed on nothing") and touches nothing else. Mirrors the dataset's `offset` perturbation (gen_games.py: pick target shifted by mm at an angle).
Run from ik_chess/: python -m pytest tests/test_knight_offset.py -q"""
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

DIRS = {"+x": 0.0, "+y": np.pi / 2, "-x": np.pi, "-y": 3 * np.pi / 2}


@pytest.mark.parametrize("uci", ["g1f3", "b1c3"])
@pytest.mark.parametrize("d", list(DIRS))
def test_knight_grasp_tolerates_4mm_offset(monkeypatch, uci, d):
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=4))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    off = 0.004 * np.array([np.cos(DIRS[d]), np.sin(DIRS[d])])
    orig = Skills.pick
    first = {"n": 0}

    def pick(self, name, c_xy, *a, **kw):
        if first["n"] == 0:                           # first attempt only, like the dataset perturbation
            first["n"] = 1
            c_xy = np.asarray(c_xy, float)[:2] + off
        return orig(self, name, c_xy, *a, **kw)
    monkeypatch.setattr(Skills, "pick", pick)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(uci))
    assert r.ok, (r.phase, r.why)
    neighbours = set(r.touches) - set(r.drag)          # the moved piece's own drag after release is the release-slide problem (tracked separately), not a neighbour touch
    assert not neighbours, f"touched {neighbours}"
    assert r.nontarget_max_disp_mm <= 0.5, r.nontarget_max_disp_mm
    del pl, mos, w
    import gc
    gc.collect()


@pytest.mark.xfail(strict=True, reason="knight b8d7 not on target at jaw mu 0.3 (verify_target: target d7 not occupied afterwards; squeeze or closing arc), owned by the IK knight work; remove this marker when fixed")
def test_refine_and_reject_g016_nd7(monkeypatch):
    """g016 ply 16 (Nb8-d7, polyhaven_staunton, seed 116) with the dataset's 3.84 mm grasp-target offset (angle 6.056 rad): the wrist camera sees the knight 3.8 mm
    away from the aim point; the neighbour-clearance gate used to reject the shifted descent AND the re-plan and the arm then descended on the wrong point
    ("jaw closed on nothing" x4). The move must succeed (found at the refined point, a relaxed tier there, or refused loudly: never a grasp at the known-wrong point)."""
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=116, arm="long", offset_frac=0.1, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k, log=(print if __import__('os').environ.get('IK_VERBOSE') else None)) for k in range(2)]
    print('b_N_0 at', np.round(w.pos('b_N_0')[:2] * 1000, 1))
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=116))
    pl.adjust = True
    b = chess.Board("rnbqk2r/ppp1bp1p/4p3/5p2/3P4/5NN1/PPP2PPP/R2QKB1R b KQkq - 1 8")
    pl.reset(b)
    off = 0.00384 * np.array([np.cos(6.056), np.sin(6.056)])
    orig, first = Skills.pick, {"n": 0}

    def pick(self, name, c_xy, *a, **kw):
        if first["n"] == 0:
            first["n"] = 1
            c_xy = np.asarray(c_xy, float)[:2] + off
        return orig(self, name, c_xy, *a, **kw)
    monkeypatch.setattr(Skills, "pick", pick)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci("b8d7"))
    assert r.ok, (r.phase, r.why)
    assert not (set(r.touches) - set(r.drag)), f"touched {set(r.touches) - set(r.drag)}"
