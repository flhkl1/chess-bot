"""TEMPORARY diagnostic for #545 (deleted before merge): plan the same moves with place_top_rel off and on; print ticks, duration, minimum clearance."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import numpy as np
import pytest

from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize("move", ["e2e4", "g1f3", "b1c3", "a2a4"])
@pytest.mark.parametrize("rel", [False, True])
def test_diag(move, rel):
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    tw = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None).twin
    tw.mo.place_top_rel = rel
    board = chess.Board()
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), board)
    p = tw.plan_move(board, chess.Move.from_uci(move), np.asarray(lh.traj[-1], float), None)
    c = p.clear_m
    print(f"DIAG {move} rel={rel} ok={p.ok} ticks={len(p.traj)} dur_s={p.duration_s:.2f} min_clear_mm={1000 * np.nanmin(c) if c is not None else None} why={p.why!r} place_top={tw.mo.place_top(np.asarray(tw.w.L.square_xy(move[2:4]), float)):.4f} z_top={tw.mo.z_top:.4f}")
