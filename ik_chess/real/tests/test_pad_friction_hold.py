"""The holding half of the pad-friction boundary (#260): with friction angle above the collar slope (mu 0.5, arctan 26.6 deg; the rig's rubber bands mu 0.8, 38.7 deg) the
collar-gripped 28 mm pawn stays in the jaws through the lift, the carry and the release at IK_NOSLIP=5. Slow tier.

This is the WHOLE e7e5 plan (grasp, lift, carry, release, target verified), which test_pad_friction.py's minimal-scene lift does not cover: that file pins only the grasp and the straight lift
(mu 0.3 ejects, mu 0.5 and 0.8 hold, at 12 yaws in test_pad_friction_yaws.py). a5c62e46 (#319) removed the helper this file imported from test_pad_friction.py, so the file failed at import (#384);
the scenario now lives here, unchanged, with the same assertion (plan.ok)."""
import os

os.environ.setdefault("MUJOCO_GL", "osmesa")

import chess
import pytest

from real.config import Config
from real.safety import EStop
from real.session import DRY, Session
from real.tests.test_boardlayout import make_model

BM = make_model("black", cx=0, cy=242.4, yaw_files=180.0, z=23.5)
AFTER_E4 = chess.Board("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1")


def _e7e5(mu, plain_plan=True):
    cfg = Config(arm="extended", clock=False, setup={"piece_profiles": "piece_profiles.json", "jaw_mu": mu})
    s = Session(cfg, BM, DRY, driver=None, out=lambda *a: None, sleep=lambda x: None, estop=EStop(use_keyboard=False, use_signal=False))
    assert s.twin.w.m.opt.noslip_iterations == 5
    if plain_plan:             # the clearance search (#232/#250) may pick another heading, tilt or jaw opening: this test pins the plain plan
        s.twin.mo.clear_search = False
    return s.twin.plan_move(AFTER_E4, chess.Move.from_uci("e7e5"), s.q_now())     # one grasp, lift, carry and release of the e7e5 pawn: no trip home, no execute pass


@pytest.mark.parametrize("mu", [0.5, 0.8])
def test_collar_grasp_holds_when_friction_angle_exceeds_the_slope(mu, monkeypatch):
    monkeypatch.setenv("IK_NOSLIP", "5")
    plan = _e7e5(mu)
    assert plan.ok, plan.why


def test_the_scenario_can_fail_a_grip_that_does_not_hold(monkeypatch):
    """Control (#384): the whole-plan check must be able to FAIL. At mu 0.3 it does not (the plain plan holds the e7e5 pawn: plan.ok True, the marginal collar grasp is the yaw-dependent #361), so the control uses mu 0.1:
    the pawn is lost and the target is not occupied afterwards (dibs 8238: mu 0.1 and 0.05 both fail with verify_target)."""
    monkeypatch.setenv("IK_NOSLIP", "5")
    plan = _e7e5(0.1)
    assert not plan.ok and "verify_target" in plan.why, (plan.ok, plan.why)
