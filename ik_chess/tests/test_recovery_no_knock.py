"""Failure recovery must never knock a piece, even at a 25 % start scatter. Reach agent's repro (seed 7, --offset 0.25, wrist mode, retries 3, Nf3): the first grasp of the knight
closed on nothing, one retry, then a 7.4 pause with the white rook beside the knight (w_R_1) knocked. Whatever the outcome of the move (it may legitimately fail), no piece may be knocked
or displaced by the recovery. Run from ik_chess/: python -m pytest tests/test_recovery_no_knock.py -q"""
import sys
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def test_failed_grasp_recovery_knocks_nothing_at_25_percent_scatter():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.25, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    before = w.snapshot()
    mover = min((n for n in before if n.startswith("w_N_")), key=lambda n: float(np.linalg.norm(w.pos(n)[:2] - np.asarray(L.square_xy("g1")))))          # the knight that is MEANT to move (g1): piece bodies are numbered by python-chess's piece_map order (descending squares), so g1 is w_N_0 and b1 is w_N_1; a hard-coded name excluded the b1 knight and only passed while the move failed to move anything (#617)
    pl.touch, pl.handled = {}, set()
    r, failed_before = pl.play_with_retries(b, chess.Move.from_uci("g1f3"), retries=3)          # (result of the last attempt, failed attempts before it)
    assert not r.knocked, f"recovery knocked {r.knocked} ({r.phase}: {r.why})"
    moved = {n: round(float(np.linalg.norm(w.pos(n)[:2] - p0[:2]) * 1000), 1) for n, (p0, _t) in before.items()
             if n != mover and np.linalg.norm(w.pos(n)[:2] - p0[:2]) * 1000 > 1.0}
    assert not moved, f"recovery displaced other pieces: {moved}"
    tilted = [n for n in before if n != mover and w.tilt_deg(n) > 15.0]
    assert not tilted, f"toppled: {tilted}"
