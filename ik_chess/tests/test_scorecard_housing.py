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


def test_the_press_pose_keeps_the_camera_housing_out_of_the_pieces():
    """#257 (scorecard cell: long arm, team27 board, measured set, white's first move Na3): the arm pressed the clock with the wrist camera housing 3.0 mm inside the white queen on d1, so the next leg
    started 'inside a piece' and the guard refused it. The press column was only checked against pieces above the button; the lowest part, where the fingertip presses, was never checked
    against pieces at all. The pose the arm is LEFT in after the press must keep the housing clear of every piece (collision gate 0.2 mm)."""
    import matrix_check as MC
    import scorecard as SC
    from ik_chess.clock import ChessClock, TimeControl
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.vision import Refiner
    from ik_chess.world import SimWorld
    wrist = SC.default_wrist("long")
    os.environ.pop("IK_WRIST_HW", None)
    if wrist == "official":
        os.environ["IK_WRIST_HW"] = "1"
    from ik_chess import arm as A
    lo3, hi3 = A.LO[3], A.HI[3]
    A.LO[3] += np.deg2rad(MC.WRIST_MARGIN_DEG)               # as in the scorecard run (the wrist stays 3 deg inside the stop)
    A.HI[3] -= np.deg2rad(MC.WRIST_MARGIN_DEG)
    try:
        L = SC.make_layout("long", "team27", MC.resolve_set("measured"), SC.NEAR_GAP[("long", "team27")], SC.RISER_MM.get(("long", "team27"), 5.5) * 1e-3, wrist)
        w = SimWorld(L, seed=1, arm=MC.ARMS["long"], offset_frac=0.10, knight_tidy=True)          # the scorecard's start scatter (a tenth of a square): it puts the d1 queen under the housing
        w.reset_arms()
        mos = [Skills(w, k, log=None) for k in range(2)]
        for mo_ in mos:
            mo_.tilts = tuple(t for t in mo_.tilts if abs(t) <= 15.0)
        pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=1))
        pl.adjust = False
        board = chess.Board()
        pl.reset(board)
        ChessClock(w, TimeControl(1500.0, 10.0))
        m, d = w.m, w.d
        found = {}
        orig = Skills.press

        def press(self, xy, who):
            try:
                return orig(self, xy, who)
            finally:                                              # the pose the arm is left in
                mujoco.mj_forward(m, d)
                arm = {b for b in range(m.nbody) if m.body(b).name.startswith(f"r{self.k}_")}
                housing = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in arm and any(k in (m.geom(g).name or "") for k in ("wristmount", "wristhw"))]
                assert housing, f"no housing geoms on robot {self.k}"
                worst, who_ = 1.0, None
                fromto = np.zeros(6)
                for n, bid in w.bid.items():
                    for pg in np.flatnonzero(m.geom_bodyid == bid):
                        for g in housing:
                            if np.linalg.norm(d.geom_xpos[g] - d.geom_xpos[pg]) > 0.15:
                                continue
                            dist = float(mujoco.mj_geomDistance(m, d, int(g), int(pg), 0.03, fromto))
                            if dist < worst:
                                worst, who_ = dist, (m.geom(g).name, n)
                found["worst"], found["who"] = worst, who_
        Skills.press = press
        try:
            pl.play_with_retries(board, chess.Move.from_uci("b1a3"), 0)
        finally:
            Skills.press = orig
        assert "worst" in found, "the move never pressed the clock"
        assert found["worst"] > -0.0002, f"after the press the housing is {-found['worst'] * 1000:.2f} mm inside a piece: {found['who']}"
    finally:
        A.LO[3], A.HI[3] = lo3, hi3
        os.environ.pop("IK_WRIST_HW", None)


def test_scorecard_stock_first_move_streams_in_range_and_never_touches_the_clock():
    """#258 and #256, from the scorecard cell stock arm / team27 / measured set / white's first move Na3 (seed 1, start scatter 0.1): every command sent to the servos during the move and the clock press must be
    inside the joint range (the stream was up to 0.43 deg beyond the wrist-roll stop, #258), and no arm geom may touch the clock body deeper than the 0.2 mm collision gate (the press grazed it by
    0.26-0.35 mm before #240, #256: kept as a regression test)."""
    import matrix_check as MC
    import scorecard as SC
    from ik_chess import arm as A
    from ik_chess.clock import ChessClock, TimeControl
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
        ChessClock(w, TimeControl(1500.0, 10.0))
        tap = SC.Tap(w, mos)
        tap.begin_ply({pl.sq2name.get("b1")})
        res, _ = pl.play_with_retries(board, chess.Move.from_uci("b1a3"), 3)
        st = tap.end_ply()
        assert res.ok, (res.phase, res.why)
        assert st["joint_limit"] == [], f"commands left the joint range: {st['joint_limit']}"
        clock = [c for c in st["collisions"] if c["cat"] == "clock"]
        assert clock == [], f"the arm touched the clock: {clock}"
    finally:
        A.LO[3], A.HI[3] = lo3, hi3


def test_scorecard_stock_plays_the_first_three_plies_of_tour_k():
    """#272, scorecard cell stock arm / team27 / measured set / tour_k seed 1 (start scatter 0.1): ply 1 Na3 and ply 2 g5 passed but ply 3 Nb5 failed 'verify_source: source square a3 not occupied'.
    Cause (bisected to #270): setup() re-assigned body names by square index but the book-keeping still used the build-time names, so the knight the planner called 'the piece on a3' was not the body that
    stood there. The three plies must play through, and the name map must match what physically stands on each square after every ply."""
    import matrix_check as MC
    import scorecard as SC
    from ik_chess import arm as A
    from ik_chess.clock import ChessClock, TimeControl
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
        ChessClock(w, TimeControl(1500.0, 10.0))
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
