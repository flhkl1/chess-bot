"""The scorecard's invariants must SEE the wrist camera. The team's measured housing is a contype-0 solid (MuJoCo's collision tree omits it, so no contact is ever reported); the official hex-nut mount
+ module collision geoms have contype 1. Tap._housing measures both with explicit mj_geomDistance. Failing test = a scorecard that would certify a move that drives the camera into a piece.
Run from ik_chess/: MUJOCO_GL=osmesa python -m pytest tests/test_scorecard_housing.py -q   (one world each, ~1.2 GB: run through dibs)"""
import os
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
sys.path.insert(0, str(ROOT / "ik_chess"))


def _world(wrist):
    os.environ.pop("IK_WRIST_HW", None)
    if wrist == "official":
        os.environ["IK_WRIST_HW"] = "1"
    import scorecard as SC
    import matrix_check as MC
    from ik_chess.motion import Skills
    from ik_chess.world import SimWorld
    arm, board = ("stock", "team27") if wrist == "team" else ("long", "b57")
    pset = MC.resolve_set("measured" if wrist == "team" else "kripner")
    L = SC.make_layout(arm, board, pset, SC.NEAR_GAP[(arm, board)], SC.RISER_MM.get((arm, board), 5.5) * 1e-3, wrist)
    w = SimWorld(L, seed=1, arm=MC.ARMS[arm], offset_frac=0.0, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    mos = [Skills(w, k, log=None) for k in range(2)]
    return SC, w, mos


@pytest.mark.parametrize("wrist", ["team", "official"])
def test_tap_sees_the_camera_housing_through_explicit_distances(wrist):
    SC, w, mos = _world(wrist)
    tap = SC.Tap(w, mos)
    try:
        assert tap.hw, f"no camera/housing geoms found for --wrist {wrist}: {tap.hw_info}"
        k = 0
        g = next(g for g in tap.hw if tap.arm_body[int(w.m.geom_bodyid[g])] == k)
        mujoco.mj_forward(w.m, w.d)
        name = "w_P_0"
        a = w.qadr[name]
        tap.begin_ply(set())
        w.d.qpos[a:a + 3] = w.d.geom_xpos[g]                  # a pawn centred on the housing geom: penetrating by construction
        mujoco.mj_forward(w.m, w.d)
        tap._housing(k)
        assert tap.min_cl["piece"] < -GATE_MM / 1000.0, f"the housing inside a pawn was not seen: min piece distance {tap.min_cl['piece'] * 1000:.2f} mm ({tap.hw_info})"
        assert any(c[0] == "housing_piece" for c in tap.coll), f"no housing_piece collision recorded: {tap.coll}"
    finally:
        os.environ.pop("IK_WRIST_HW", None)


GATE_MM = 0.2
