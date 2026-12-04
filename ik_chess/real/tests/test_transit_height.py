"""#191: the planner's transits stay inside the workspace box the safety layer enforces (the TCP z limit of the rig), with a margin, on both the stock and the long arm and for the standard piece sets.
On nov21-int the long arm's go-home / park legs climbed to the imaging pose (TCP 0.50 m) while the session (and the safety box, 0.40 m) treat HOME_Q as the home, so 10 of 16 test_session tests were refused
('TCP [..] outside the workspace box at tick 77'); raising the box only moved the failing tick to 0.455 m. Run from ik_chess/: python -m pytest real/tests/test_transit_height.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import numpy as np
import pytest

from real.config import Config
from real.session import DRY, Session
from real.tests.test_boardlayout import make_model

ROOT = Path(__file__).resolve().parents[3]
AFTER_E4 = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")
MARGIN = 0.010                      # m below the box top


def _long_arm(set_):
    cfg = Config(arm="long", clock=False, setup=set_)
    return cfg, make_model("black", cx=0, cy=242.4, yaw_files=180.0, z=23.5)


def _stock(set_):
    from real.boardlayout import load_model
    p = ROOT / "calib" / "ik_real.json"
    if not p.exists():
        pytest.skip("the nov21 calibration is not checked out")
    cfg = Config.load(str(p))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    return cfg, load_model(str(ROOT / "calib" / "board_model.json"))


CASES = {"long arm, team set": lambda: _long_arm({"piece_profiles": "piece_profiles.json"}),
         "long arm, library set": lambda: _long_arm({}),
         "stock arm, team rig": lambda: _stock(None)}


@pytest.mark.parametrize("case", [pytest.param(c, marks=pytest.mark.xfail(strict=True, raises=AssertionError, reason="#444: on the long arm the team-set e7 pawn topples at the release (this case ran on the removed 50/50 arm before)")) if c == "long arm, team set" else c for c in CASES])
def test_every_leg_of_a_move_stays_inside_the_workspace_box_with_margin(case):
    cfg, bm = CASES[case]()
    s = Session(cfg, bm, DRY, out=lambda *a, **k: None)
    top = cfg.workspace_z_m[1]
    plan = s.twin.plan_move(AFTER_E4, chess.Move.from_uci("e7e5"), s.home.copy(), None)
    assert plan.ok, plan.why
    z = np.array([s.twin.tcp_of(q[:5])[2] for q in plan.traj])
    assert z.max() <= top - MARGIN, f"{case}: the plan climbs to {z.max():.3f} m, box top {top:.3f} m"
    assert s.at_home(plan.traj[-1]), f"{case}: the plan must end at the session's home pose"


@pytest.mark.parametrize("case", list(CASES))
def test_go_home_from_the_ready_pose_stays_inside_the_box(case):
    """The leg that failed in test_session: the arm is at the ready pose (not parked) and the session sends it home first."""
    cfg, bm = CASES[case]()
    s = Session(cfg, bm, DRY, out=lambda *a, **k: None)
    rest = s.twin.plan_go_home(s.ready.copy(), AFTER_E4)
    z = np.array([s.twin.tcp_of(q[:5])[2] for q in rest.traj])
    top = cfg.workspace_z_m[1]
    assert z.max() <= top - MARGIN, f"{case}: go home climbs to {z.max():.3f} m, box top {top:.3f} m"
