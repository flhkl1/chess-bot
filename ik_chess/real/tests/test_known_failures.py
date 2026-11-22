"""Known planner failures on the team's rig (#167): each is a FAILING regression test first (strict xfail: the day a fix makes it pass, pytest turns red until the xfail is removed), then the fix. No flags that pass one case:
the fix must hold across the scorecard. Cases from scripts/nov21_validate.py RUNG0 on the stock rig (corrected calibration, fitted board tilt, pieces measured)."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import json
from pathlib import Path

import chess
import numpy as np
import pytest

from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session

ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "ik_real.json").exists(), reason="needs the nov21 calibration")
RUNG0 = {c[0]: (c[1], c[2]) for c in json.loads((Path(__file__).parent / "rung0.json").read_text())}


def _session(mu):
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.setup["jaw_mu"] = mu
    return Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None)


CASES = [
    pytest.param("promotion", 0.8, id="promotion-mu0.8-IK-infeasible", marks=pytest.mark.xfail(strict=True, reason="plan_place: IK infeasible for every yaw/tilt (a1 is beyond the stock arm's reach with the grasp heights; #167)")),
    pytest.param("d-pawn two", 0.3, id="d-pawn-two-mu0.3-target-not-occupied", marks=pytest.mark.xfail(strict=True, reason="verify_target: the pawn is not on d5 afterwards at mu 0.3 (#167)")),
    pytest.param("e-pawn", 0.3, id="e-pawn-mu0.3-target-not-occupied", marks=pytest.mark.xfail(strict=True, reason="verify_target: the pawn is not on e5 afterwards at mu 0.3 (#167)")),
    pytest.param("bishop f8", 0.3, id="bishop-f8-mu0.3-smoothed-path", marks=pytest.mark.xfail(strict=True, reason="executed (smoothed) path 3.5 mm from a piece where the waypoint path was clearer (#167)")),
    pytest.param("pawn across the hinge", 0.8, id="pawn-across-the-hinge-mu0.8"),
    pytest.param("capture to tray", 0.8, id="capture-to-tray-mu0.8"),
    pytest.param("en passant", 0.8, id="en-passant-mu0.8"),
]


@pytest.mark.parametrize("case,mu", CASES)
def test_rung0_move_plans_on_the_team_rig(case, mu):
    s = _session(mu)
    fen, uci = RUNG0[case]
    plan = s.twin.plan_move(chess.Board(fen), chess.Move.from_uci(uci), s._sim_q.copy(), None)
    assert plan.ok, plan.why
    assert len(plan.traj) > 100 and np.isfinite(plan.traj).all()
