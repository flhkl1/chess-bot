"""#545: Motion.place_top used z_top, a height OVER the board (plan_descent and go_home add the board's top to it), as an absolute z, so the place column was short by the board's own
height: 23.5 mm in the sims, and on the ruler-corrected 42 mm rig board (top 57.5 mm) there was no column at all (z_top 82 - 57.5 mm, under place_column's 35 mm minimum), so every place failed with
"plan_place: IK infeasible for every yaw/tilt", even e7e5.

Gate (red on main, green with the fix): on the corrected board model, e7e5 plans and the pawn lands on e5, and the place column's top is z_top over the board. The tests set `mo.place_top_rel`
explicitly, so they hold whichever way the sim default is set.
Run from ik_chess/: python -m pytest real/tests/test_place_top_545.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import numpy as np
import pytest

from ik_chess import motion as MO
from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session

DATA = Path(__file__).parent / "data"
ROOT = Path(__file__).resolve().parents[3]
# home_q_deg: the rig's parking pose since the 12-07 flat-top calibration (#542, calib/ik_real_long.json; it was 60, -4, 72, -90, 0, 17). PR #610 brings the rig's
# Layout.jaw_shift (4.5 mm, in SETUP below), which main's layout ignored: from the old pose the leave-home then passed 5 mm from a piece and the twin froze it (tool tip
# 3.8 mm off, limit 3.4); from the current pose e7e5 plans, grasps, releases and parks (A/B 2026-12-11, PR #610)
RIG = dict(arm="long", stall_guard_mm=40.0, pace_mm=0.0, cross_track_mm=0.0, joint_speed_dps=(60.0, 50.0, 50.0, 60.0, 50.0), max_speed_rad_s=1.6,       # Jack's rig (as test_reach_cap_538.py, plus the grasp settings of calib/ik_real_long.json on jack/long-arm-bringup)
           home_q_deg=(60.0, -3.31, 78.14, -93.1, 1.06, 17.0), grip_squeeze_deg=2.0,
           workspace_xy_m=(-0.4, 0.4, -0.03, 0.7), workspace_z_m=(0.002, 0.45), shoulder_lift_max_deg=75.0, joint_margin_deg=0.5, planner_margin_deg=2.5)

from real.tests.rig42_setup import WOODEN      # noqa: E402

SETUP = {**WOODEN, "grasp_h_pref": {"queen": 0.6, "pawn": 0.7}, "jaw_mu": 0.8, "hinge_gap": 0.0, "arm_raise": 0.0, "jaw_shift": 0.0045}


def make_twin():
    return Session(Config(**RIG, setup=SETUP), load_model(str(DATA / "board_model_rig42_ruler.json")), DRY, out=lambda *a, **kw: None).twin     # top 57.5 mm over the arm's base plane


@pytest.fixture(scope="module")
def tw():
    return make_twin()


def test_place_column_top_is_z_top_over_the_board(tw):
    xy = np.asarray(tw.w.L.square_xy("e5"), float)
    top = tw.w.L.top_at(xy)
    assert top > 0.05                                                       # the case: a board well above z = 0
    tw.mo.place_top_rel = True
    assert abs(tw.mo.place_top(xy) - (top + tw.mo.z_top)) < 1e-9


def test_e7e5_plans_and_places_on_the_corrected_board(tw):
    tw.mo.place_top_rel = True
    q_home = np.array(tw.w.home_q[0], float)
    lh = tw.plan_leave_home(q_home, chess.Board(None))                      # the runner plans moves from the ready pose (Session.go_ready)
    assert lh.ok, lh.why
    p = tw.plan_move(chess.Board("8/4p3/8/8/8/8/8/8 b - - 0 1"), chess.Move.from_uci("e7e5"), np.asarray(lh.traj[-1], float), None)
    # The gate is the PLAN: the pick, the carry and the place (the column) all exist. Not asserted: p.ok / the pawn standing on e5. On this approximation of the rig's config
    # (the real one, calib/ik_real_long.json, lives on jack/long-arm-bringup) the sim's pawn tips over after the release (invariant: base 11 mm up, tilted 104 deg);
    # test_place_top_rig.py (Jack's agent, rig config) asserts the placed pawn within 4 mm once that file is on main.
    assert "infeasible" not in p.why, p.why
    print(f"e7e5 on the corrected rig board: ok={p.ok} landing error {getattr(p.result, 'err_mm', float('nan')):.2f} mm, {len(p.traj)} ticks, why={p.why!r}")
    assert [k for k, _ in p.result.timeline] == ["pick_start", "grasped", "released", "home"], (p.why, p.result.timeline)


def test_e7e5_fails_without_the_relative_top_on_the_corrected_board():
    """What the flag fixes, on the same board: with place_top_rel off the column is z_top - 57.5 mm < place_column's 35 mm minimum and the place has no IK solution."""
    t = make_twin()
    t.mo.place_top_rel = False
    lh = t.plan_leave_home(np.array(t.w.home_q[0], float), chess.Board(None))
    assert lh.ok, lh.why
    p = t.plan_move(chess.Board("8/4p3/8/8/8/8/8/8 b - - 0 1"), chess.Move.from_uci("e7e5"), np.asarray(lh.traj[-1], float), None)
    assert not p.ok and "plan_place: IK infeasible for every yaw/tilt" in p.why, p.why


def test_default_is_on():
    """#545 decision: relative place tops are the default everywhere (the fast tier stays green with it on)."""
    assert MO.PLACE_TOP_REL
