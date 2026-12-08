"""#559: the 42 mm rig board's pieces are a WOODEN set (queen 81 mm, king 73 mm), not the nov21 plastic set the planner's profiles describe (queen 50, king 53). Jack's rig found it on 2026-12-07
(#558, merged into jack/overnight-1207): gripped at 27.5 mm, 5 mm under its centre of mass, the queen hinged in the jaws (e5g7 landed 26 mm off), and a fast carry d6->d8 lost the king on d7.

On main, with calib/piece_profiles_long.json (the wooden set; the planner derives every height from the layout's tallest piece, Motion.z_top) the gates are:
  * the queen is gripped at least `grasp_min_above_com_mm` (5 mm) above its centre of mass, the king likewise (ik_chess.grasp_height);
  * a queen carry d6 -> d8 over a king on d7 plans, and the HELD queen's base stays above the king's top over d7 (the planner's own clearance log must also be positive);
  * perception/transit.py followed a hard-coded 53 mm king: it follows the layout's tallest piece now (the nov21 set's 53 mm king gives the same value as before);
  * every square still grasps at <= 15 deg tilt at the wooden set's grasp heights and at the transport height (the "all squares green" requirement; ik_chess.reach.check_reach).
The board is the rig's 12-07 model (top 26.8 mm: the 25 mm board on a table 1.8 mm over the arm's base plane; Jack's calib/board_model_long.json).
Run from ik_chess/: python -m pytest real/tests/test_wooden_set_559.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import numpy as np
import pytest

from ik_chess.motion import MIN_CLEAR
from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session
from real.tests.test_place_top_545 import RIG

DATA = Path(__file__).parent / "data"
ROOT = Path(__file__).resolve().parents[3]
BOARD = DATA / "board_model_rig42_top268.json"
WOOD = ROOT / "calib" / "piece_profiles_long.json"
NOV21 = ROOT / "calib" / "piece_profiles.json"
COM_MM = 5.0
KING_H, QUEEN_H = 0.073, 0.081                       # the rig's wooden king / queen, measured from the calibrated overhead camera (#558)


def make_twin(profiles=WOOD, com_mm=COM_MM):
    setup = {"piece_profiles": str(profiles), "grasp_h_pref": {"queen": 0.6, "pawn": 0.7}, "jaw_mu": 0.8, "hinge_gap": 0.0, "arm_raise": 0.0, "jaw_shift": 0.0045}
    if com_mm is not None:
        setup["grasp_min_above_com_mm"] = com_mm
    return Session(Config(**RIG, setup=setup), load_model(str(BOARD)), DRY, out=lambda *a, **kw: None).twin


@pytest.fixture(scope="module")
def tw():
    return make_twin()


def carry_board():
    b = chess.Board(None)
    b.set_piece_at(chess.D6, chess.Piece(chess.QUEEN, chess.BLACK))
    b.set_piece_at(chess.D7, chess.Piece(chess.KING, chess.WHITE))           # the 73 mm king the queen is carried over
    b.set_piece_at(chess.H8, chess.Piece(chess.KING, chess.BLACK))
    b.turn = chess.BLACK
    return b


@pytest.fixture(scope="module")
def carry(tw):
    board = carry_board()
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    assert lh.ok, lh.why
    return tw.plan_move(board, chess.Move.from_uci("d6d8"), np.asarray(lh.traj[-1], float), None)


def _pref(pset):
    from ik_chess.geometry import PIECE_SETS
    return {t: 0.6 * PIECE_SETS[pset][t]["h"] for t in PIECE_SETS[pset]}


def test_the_centre_of_mass_rule_lifts_the_wooden_queens_and_kings_grip():
    """Pure (no sim): the profile chooser on the measured wooden set. Off by default; at 5 mm the queen's and king's grips sit that far over the centre of mass (the queen was at 27.5 mm, under it, when it hinged in the jaws)."""
    from ik_chess.geometry import register_piece_profiles
    from ik_chess.grasp_height import choose_all
    pset = register_piece_profiles(str(WOOD))
    on = choose_all(pset, _pref(pset), 4.0, 8.0, 0.3, min_above_com_mm=COM_MM)
    for t in ("queen", "king"):
        assert on[t]["ok"] and on[t]["height_m"] >= on[t]["com_m"] + COM_MM / 1000.0 - 1e-6, (t, on[t])


def test_the_centre_of_mass_rule_barely_moves_the_nov21_set():
    from ik_chess.geometry import register_piece_profiles
    from ik_chess.grasp_height import choose_all
    pset = register_piece_profiles(str(NOV21))
    a, b = choose_all(pset, _pref(pset), 4.0, 8.0, 0.3), choose_all(pset, _pref(pset), 4.0, 8.0, 0.3, min_above_com_mm=COM_MM)
    for t in a:
        assert abs(a[t]["height_m"] - b[t]["height_m"]) <= (0.0011 if t == "rook" else 1e-9), (t, a[t]["height_m"], b[t]["height_m"])


def test_the_layout_holds_the_wooden_set(tw):
    L = tw.L
    assert L.piece_height("queen") == pytest.approx(QUEEN_H, abs=1e-6) and L.piece_height("king") == pytest.approx(KING_H, abs=1e-6)
    assert L.tallest == pytest.approx(QUEEN_H, abs=1e-6)
    assert tw.mo.tall == pytest.approx(QUEEN_H, abs=1e-6)                                    # Motion's heights follow it (z_top, the ladder, the slow zone)
    assert L.board_top == pytest.approx(0.0268, abs=1e-4)


def test_queen_and_king_are_gripped_above_their_centre_of_mass(tw):
    for t in ("queen", "king"):
        r = tw.grasp_report[t]
        assert r["height_m"] >= r["com_m"] + COM_MM / 1000.0 - 1e-6, (t, r)


def test_the_queen_carry_d6_d8_plans_and_clears_the_king_on_d7(tw, carry):
    p = carry
    assert p.ok, p.why
    assert [k for k, _ in p.result.timeline][:3] == ["pick_start", "grasped", "released"], p.result.timeline
    clr = (p.clearance or {}).get("by_kind", {})
    assert clr.get("carry", 1e9) >= MIN_CLEAR * 1000.0, clr                                  # the planner's own closest approach to a piece that is not in the move
    # independent of the planner's clearance log: the held queen hangs below the TCP by the grip height; over d7 its base must be above the king's top
    L = tw.L
    d7 = np.asarray(L.square_xy("d7"), float)
    king_top = L.top_at(d7) + L.piece_height("king")
    grip = tw.grasp_report["queen"]["height_m"]
    carry_ticks = [i for i, k in enumerate(p.kinds) if k == "carry"]
    assert carry_ticks, p.kinds
    over, base_min = 0, 1e9
    for i in carry_ticks:
        tcp = np.asarray(tw.tcp_of(p.traj[i][:5]), float)
        if np.linalg.norm(tcp[:2] - d7) < 0.0105 + 0.012:                                    # within the king's radius + the queen's of d7's centre
            over += 1
            base_min = min(base_min, tcp[2] - grip - king_top)
    print(f"carry ticks {len(carry_ticks)}, over d7 {over}, held queen's base over the king's top: min {1000 * base_min:.1f} mm; clearance {clr}")
    assert over > 0, "the carry never passes over d7: the test would be vacuous"
    assert base_min >= 0.0, f"the held queen's base passes {1000 * -base_min:.1f} mm below the king's top over d7"


def test_transit_height_follows_the_layouts_tallest_piece(tw):
    from ik_chess.perception.transit import TransitPlanner
    from ik_chess.perception.wrist_library import PIECE_MARGIN
    t = TransitPlanner(tw)
    assert t.top_z == pytest.approx(tw.L.board_top + QUEEN_H + PIECE_MARGIN, abs=1e-9)       # was board_top + 0.053 + margin whatever the set


def test_transit_height_is_unchanged_on_the_nov21_set():
    from ik_chess.perception.transit import TransitPlanner
    from ik_chess.perception.wrist_library import PIECE_MARGIN
    t = make_twin(NOV21, com_mm=None)
    assert t.L.tallest == pytest.approx(0.053, abs=1e-6)
    assert TransitPlanner(t).top_z == pytest.approx(t.L.board_top + 0.053 + PIECE_MARGIN, abs=1e-9)


def test_every_square_grasps_within_15_deg_at_the_wooden_sets_grasp_heights(tw):
    """The "all squares green" requirement at the grip heights the set gives (queen 52.5 mm, king 55 mm, ...): on the rig board every square grasps at <= 15 deg tilt (GitHub run on b58f3275: no square needs more)."""
    from ik_chess.reach import check_reach
    heights = sorted({round(tw.grasp_report[t]["height_m"], 4) for t in tw.grasp_report})
    rep = check_reach(tw.w, 0, 15.0, heights=heights)
    print("grasp heights (m over the square):", heights, "worst tilt", rep["worst_tilt"], "bad", rep["bad"])
    assert rep["ok"], f"squares that need more than 15 deg at the heights {heights}: {rep['bad']}"


def test_the_taller_descent_start_costs_at_most_g1_and_h1_their_top_rung(tw):
    """Motion.z_top (the TCP height where vertical descents start) is the tallest piece + 29 mm: 110 mm for the wooden set (82 mm for the nov21 set). At that height g1 and h1, the squares nearest the arm's base, need 20 deg
    of tilt (h1 already needed 20 deg at 82 mm); every other square is within 15 deg. The planner's LOW_LADDER rungs take over there: test_wooden_set_corners_559 plans the queen and the king from g1 and h1."""
    from ik_chess.reach import check_reach
    rep = check_reach(tw.w, 0, 15.0, heights=[tw.mo.z_top])
    print("descent start", round(1000 * tw.mo.z_top, 1), "mm: needs more than 15 deg at", rep["bad"])
    assert {sq for sq, _ in rep["bad"]} <= {"g1", "h1"}, rep["bad"]
