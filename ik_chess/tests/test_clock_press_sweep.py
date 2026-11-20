"""g004 ply 3 regression (border 0.015, full back ranks): after the clock press the go-home path must not sweep the board at piece height, and a whole
move including the press and the go-home must touch nothing.  Run from ik_chess/: python -m pytest tests/test_clock_press_sweep.py -q"""
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import PIECE_SETS, layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _play_e2e4():
    L = layout_for(0.057, "long", two_robots=True, border=0.015, piece_set="dgt_plastic_95")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.05, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=4))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    tallest = max(PIECE_SETS[L.piece_set][t]["h"] * L.piece_scale for t in ("king", "queen"))
    half = 4 * L.square + L.border
    cx, cy = L.center
    samples = []                                        # (x, y, z) of both TCPs while the gripper is over the board footprint

    def hook(srv):
        for k, rb in enumerate(w.meta["robots"]):
            p = w.d.site_xpos[rb["site"]]
            if abs(p[0] - cx) < half and abs(p[1] - cy) < half and mos[k].held is None and mos[k]._kind in ("park", "press", "retreat"):
                samples.append((k, float(p[2])))
    w.clock.hooks.append(hook)
    p0 = dict(w.pressed)
    r = pl.play(b, chess.Move.from_uci("e2e4"))
    assert r.ok, (r.phase, r.why)
    assert sum(w.pressed.values()) - sum(p0.values()) == 1, f"one ply must produce exactly one clock press: {p0} -> {w.pressed}"
    return L, r, samples, tallest, pl


def test_press_and_go_home_at_the_narrow_border():
    L, r, samples, tallest, pl = _play_e2e4()
    assert not any(v > 0 for v in r.touches.values()) and r.nontarget_max_disp_mm <= 0.5, (r.touches, r.drag, r.nontarget_max_disp_mm)   # a zero count in `touches` is a drag entry, not a touch
    low = [s for s in samples if s[1] < L.board_top + tallest + 0.010 and s[0] == pl.rk]
    # while parking or leaving the clock the gripper may be over the board footprint only above the tallest piece
    assert not low, f"{len(low)} samples of the {pl.rk}-arm gripper over the board below {1000*(L.board_top+tallest+0.010):.0f} mm during park/press/retreat; lowest {min(s[1] for s in low):.3f}"


@pytest.mark.xfail(strict=True, reason="pawn e2e4 release drag 2.14 mm, pre-existing since <=98dad42a; owned by ik-release (remove this marker when fixed)")
def test_released_pawn_does_not_drag():
    L, r, samples, tallest, pl = _play_e2e4()
    assert not r.drag, r.drag
