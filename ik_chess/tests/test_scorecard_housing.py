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


def test_scorecard_stock_plays_the_first_three_plies_of_tour_k():
    """#272, scorecard cell stock arm / team27 / measured set / tour_k seed 1 (start scatter 0.1): ply 1 Na3 and ply 2 g5 passed but ply 3 Nb5 failed 'verify_source: source square a3 not occupied'.
    Cause (bisected to #270): setup() re-assigned body names by square index but the book-keeping still used the build-time names, so the knight the planner called 'the piece on a3' was not the body that
    stood there. The three plies must play through, and the name map must match what physically stands on each square after every ply."""
    import matrix_check as MC
    import scorecard as SC
    from ik_chess import arm as A
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.vision import Refiner
    from ik_chess.world import SimWorld
    wrist = SC.default_wrist("stock")
    os.environ.pop("IK_WRIST_HW", None)
    lo3, hi3 = A.LO[3], A.HI[3]
    A.LO[3] += np.deg2rad(MC.WRIST_MARGIN_DEG)
    A.HI[3] -= np.deg2rad(MC.WRIST_MARGIN_DEG)
    try:
        L = SC.make_layout("stock", "team27", MC.resolve_set("measured"), SC.NEAR_GAP[("stock", "team27")], SC.RISER_MM.get(("stock", "team27"), 5.5) * 1e-3, wrist)
        w = SimWorld(L, seed=1, arm=MC.ARMS["stock"], offset_frac=0.10, knight_tidy=True)
        w.reset_arms()
        mos = [Skills(w, k, log=None) for k in range(2)]
        for mo_ in mos:
            mo_.tilts = tuple(t for t in mo_.tilts if abs(t) <= 15.0)
        pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=1))
        pl.adjust = False
        board = chess.Board()
        pl.reset(board)
        for uci in ("b1a3", "g7g5", "a3b5"):
            mv = chess.Move.from_uci(uci)
            res, _ = pl.play_with_retries(board, mv, 3)
            assert res.ok, f"{uci}: {res.phase}: {res.why}"
            board.push(mv)
            for sq, name in pl.sq2name.items():
                at = L.square_of_xy(w.pos(name)[:2])
                assert at == sq, f"after {uci}: the map says {name} is on {sq} but it stands on {at}"
    finally:
        A.LO[3], A.HI[3] = lo3, hi3
