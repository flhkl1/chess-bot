"""#442: a hover plan on the long arm must never come out of the planner outside the safety layer's limits. The long arm's ready pose has wrist_flex 93.89 deg (the planner's own limit); the smoothing spline
overshot it to 94.018 deg, past the safety limit 93.9998, and `SafetyAbort: joint 3 out of limits at tick 11` rejected the whole hover (found by #434 converting test_session to the long arm). MockDriver, no hardware."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import json
from pathlib import Path

import chess
import numpy as np

from real.config import Config
from real.driver import MockDriver
from real.safety import EStop
from real.session import DRY, HOVER, Session
from real.tests.test_boardlayout import make_model

RIG_JAW_MU = float(json.loads((Path(__file__).resolve().parents[3] / "calib" / "ik_real.json").read_text())["setup"]["jaw_mu"])
CFG = Config(arm="ext:140,150", clock=False, setup={"piece_profiles": "piece_profiles.json", "jaw_mu": RIG_JAW_MU})
BM = make_model("black", cx=0, cy=242.4, yaw_files=180.0, z=23.5)
AFTER_E4 = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")


def _sess(mode, driver=None):
    return Session(CFG, BM, mode, driver=driver, out=lambda *a: None, sleep=lambda s: None, estop=EStop(use_keyboard=False, use_signal=False))


def test_long_arm_hover_stays_inside_the_safety_limits_from_the_ready_pose():
    s0 = _sess(DRY)
    d = MockDriver(s0.ready, lag=1.0)
    s = _sess(HOVER, d)
    rep = s.robot_move(AFTER_E4, chess.Move.from_uci("e7e5"))         # raised SafetyAbort (wrist_flex 94.018 deg) before the fix
    assert rep.executed
    sent = np.array(d.sent)
    lim = s.base_lim
    assert (sent[:, :5] <= lim.hi[:5] + 1e-9).all() and (sent[:, :5] >= lim.lo[:5] - 1e-9).all(), np.degrees(sent[:, 3]).max()
    assert abs(np.degrees(sent[:, 3]).max() - 93.89) < 0.2          # it still reaches the planner's limit: the clamp does not move the pose
