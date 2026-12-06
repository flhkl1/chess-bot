"""World setup with empty / sparse boards (all absent pieces must park without MuJoCo running out of stack) and the
board-model round trip through the scene. Run from ik_chess/: python -m pytest tests -q"""
import sys
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

FENS = ["8/8/8/8/8/8/8/8 w - - 0 1",
        "4k3/8/8/8/8/8/8/4K3 w - - 0 1",
        "4k3/8/8/8/8/8/p5K1/1R6 b - - 0 1",
        "8/5pk1/8/8/8/8/5PK1/3R4 w - - 0 1",
        "3r4/8/8/3k4/8/8/2PK4/3R4 b - - 0 1"]


def test_empty_and_sparse_setups():
    for fen in FENS:
        b = chess.Board(fen)
        L = layout_for(0.04, "extended", two_robots=True)
        w = SimWorld(L, seed=1, arm="extended")
        sq2name = w.setup(b)
        assert w.sanity() == [], fen
        assert len(sq2name) == len(b.piece_map())
        assert np.isfinite(w.d.qpos).all()
        for _ in range(200):          # stays stable
            import mujoco
            mujoco.mj_step(w.m, w.d)
        assert np.isfinite(w.d.qpos).all() and w.d.ncon < 400, (fen, w.d.ncon)
