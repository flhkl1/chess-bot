"""Pad friction against the collar slope (#260). The 28 mm measured pawn is gripped at the real rig's grasp height (grasp_h_pref pawn 0.7 = TCP 17.5 mm), where the pad
sits on the sloped collar flare. The pad holds it only if the friction angle arctan(mu) exceeds the slope there: bare printed pads, mu 0.3, give arctan = 16.7 deg, which
is less than the flare, so once the contact is rigid (IK_NOSLIP=5, no creep) the pawn is squeezed out of the jaws during the lift and topples (the old release check
printed "stuck in the gripper"). The rig's rubber-band pads (calib/ik_real.json setup.jaw_mu 0.8, arctan 38.7 deg) hold it, and so do mu 0.5 (26.6 deg).
The soft contact at IK_NOSLIP=0 creeps and hid this. This pins the boundary as physics, not a known failure: mu 0.3 ejects, mu 0.5 and 0.8 hold. Evidence: PR #260.
Run from ik_chess/: IK_NOSLIP=5 python -m pytest real/tests/test_pad_friction.py -q"""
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
    if plain_plan:             # the clearance search (#232/#250) may pick another heading, tilt or jaw opening that happens to hold the pawn at mu 0.3: this test pins the plain plan
        s.twin.mo.clear_search = False
    return s.twin.plan_move(AFTER_E4, chess.Move.from_uci("e7e5"), s.q_now())     # one grasp, lift, carry and release of the e7e5 pawn: no trip home, no execute pass


def test_bare_printed_pads_eject_the_pawn_gripped_on_its_collar(monkeypatch):
    monkeypatch.setenv("IK_NOSLIP", "5")
    plan = _e7e5(0.3)
    assert not plan.ok and "release" in plan.why, plan.why
