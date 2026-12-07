"""The long rig's corrected board model (calib/board_model_long.json, 2026-12-07: board top 57.5 mm over the arm's base plane) left no place column:
Motion.place_top used z_top (a height ABOVE the board, as plan_descent and go_home use it) as an absolute z, so the column was 82 - 57.5 mm, under
place_column's 35 mm minimum, and every move failed with "plan_place: IK infeasible for every yaw/tilt" (#542). The rig's setup.place_top_relative
puts the column's top z_top over the board; the default (off) leaves the sims as they were. Since the 12-07 14:50 recalibration the rig's top is
26.8 mm (the absolute-z column would be 26.8 mm short instead of 57.5), so the precondition only asks for a board above z = 0 (main, #439)."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import numpy as np
import pytest

from ik_chess import motion as MO
from real.boardlayout import load_model
from real.config import Config
from real.twin import Twin

ROOT = Path(__file__).resolve().parents[3]
CFG = ROOT / "calib" / "ik_real_long.json"
pytestmark = pytest.mark.skipif(not CFG.exists(), reason="needs the long rig's calibration in calib/")


@pytest.fixture(scope="module")
def tw():
    cwd = os.getcwd()
    os.chdir(ROOT)                                  # the rig's config names its files relative to the repo root
    try:
        cfg = Config.load(str(CFG))
        yield Twin(cfg, load_model(cfg.board_model))
    finally:
        os.chdir(cwd)


def test_place_column_starts_z_top_over_the_board(tw):
    xy = np.asarray(tw.w.L.square_xy("d5"), float)
    assert tw.mo.place_top_rel
    assert tw.w.L.top_at(xy) > 0.02                 # the case: a board above z = 0 (57.5 mm on the 02:09 model, 26.8 mm since the 12-07 14:50 recalibration)
    assert abs(tw.mo.place_top(xy) - (tw.w.L.top_at(xy) + tw.mo.z_top)) < 1e-9
    assert not MO.PLACE_TOP_REL                     # the default stays off: sims plan as before


def test_rig_places_a_pawn_on_the_corrected_board(tw):
    q_home = np.array(tw.w.home_q[0], float)
    lh = tw.plan_leave_home(q_home, chess.Board(None))      # the runner plans moves from the ready pose (Session.go_ready)
    assert lh.ok, lh.why
    p = tw.plan_move(chess.Board("8/3p4/8/8/8/8/8/8 b - - 0 1"), chess.Move.from_uci("d7d5"), np.asarray(lh.traj[-1], float), None)
    assert p.ok, p.why
    w = tw.w
    pawn = next(n for n in w.names if w.where.get(n) == ("sq", "d5"))
    assert np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy("d5"))) < 0.004
