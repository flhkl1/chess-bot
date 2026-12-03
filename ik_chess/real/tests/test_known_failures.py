"""Known planner failures on the team's rig (#167): each is a FAILING regression test first (strict xfail: the day a fix makes it pass, pytest turns red until the xfail is removed), then the fix. No flags that pass one case:
the fix must hold across the scorecard. Cases from scripts/nov21_validate.py RUNG0 on the stock rig (corrected calibration, fitted board tilt, pieces measured).

d-pawn two and e-pawn run at the rig's REAL pad friction, 0.8 (calib/ik_real.json setup.jaw_mu; user decision 2026-12-02, #364). They were mu 0.3 cases (ids '...-mu0.3-target-not-occupied') that reproduced the Nov 21 failure on the bare printed
pads: the pawn lost in the jaws, 'verify_target: target d5 / e5 not occupied afterwards'. That bare-pad slip is HISTORY, no longer the rig: the pads are rubber bands since 2026-11-21 16:00. Bare-pad (mu 0.3) slip and ejection stay covered
where they are measured, in the dedicated grip tests: real/tests/test_pad_friction.py (the 28 mm measured pawn at the collar: mu 0.3 slips out, 0.5 and 0.8 hold) and tests/test_jaw_friction.py (the friction MuJoCo applies on the pad contacts). A pass here means
the twin's plan ends with the pawn on its target square (plan.ok includes the twin's own verify_target: occupied afterwards), within the planner's own limits."""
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


def _model(dy_mm):
    """The team's board model, shifted `dy_mm` along the robot-frame y axis (negative = toward the arm): the reach agent's recommended placement is the board 35 mm toward the arm (#142)."""
    d = json.loads((ROOT / "calib" / "board_model.json").read_text())
    if dy_mm:
        d["corners_mm"] = {k: [v[0], v[1] + dy_mm, v[2]] for k, v in d["corners_mm"].items()}
        d["center_mm"] = [d["center_mm"][0], d["center_mm"][1] + dy_mm, d["center_mm"][2]]
        if d.get("origin_mm"):
            d["origin_mm"] = [d["origin_mm"][0], d["origin_mm"][1] + dy_mm, d["origin_mm"][2]]
    return load_model(d)


def _session(mu, dy_mm=0.0):
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.setup["jaw_mu"] = mu
    return Session(cfg, _model(dy_mm), DRY, out=lambda *a, **k: None)


CASES = [
    pytest.param("promotion", 0.8, id="promotion-mu0.8-IK-infeasible", marks=pytest.mark.xfail(strict=True, reason="out of reach at the current placement; fixed by moving the board 35 mm (#142): plan_place IK infeasible for every yaw/tilt")),
    pytest.param("d-pawn two", 0.8, id="d-pawn-two-mu0.8"),           # user decision 2026-12-02 (#364): these two run at the rig's real friction, calib/ik_real.json setup.jaw_mu 0.8 (were mu 0.3, the bare printed pad)
    pytest.param("e-pawn", 0.8, id="e-pawn-mu0.8"),
    pytest.param("bishop f8", 0.3, id="bishop-f8-mu0.3-smoothed-path"),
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


RANK8 = "at the moved placement (35 mm toward the arm) rank 8 sits next to the arm's base: 'no clear transport path' / 'blocked at the square centre' (known-failures run 3797; the moved placement is NOT recommended until the scorecard settles both placements; #167)"
MOVED = [pytest.param(c, 0.8, id=f"{c.replace(' ', '-')}-mu0.8",
                      marks=[])     # promotion and queen d8 XPASSed (strict) on main, dibs 5111: now real tests; king e8 and O-O-O XPASSed (strict) on main a62b7d21 (dibs 8117), same here (#390, #167); O-O XPASSes (strict) with the stiff pads at friction 0.8 (#364, dibs 8512 on 7ff75e53; it was the one case still marked on main): now a real test too
         for c in RUNG0]


@pytest.mark.parametrize("case,mu", MOVED)
def test_every_rung0_move_plans_with_the_board_35_mm_toward_the_arm(case, mu):
    """The reach agent's recommended placement (board 35 mm toward the arm, #142): promotion and every other rung-0 move PASS here (a real test, not xfail)."""
    s = _session(mu, dy_mm=-35.0)
    fen, uci = RUNG0[case]
    plan = s.twin.plan_move(chess.Board(fen), chess.Move.from_uci(uci), s._sim_q.copy(), None)
    assert plan.ok, plan.why
    assert len(plan.traj) > 100 and np.isfinite(plan.traj).all()


# ---- game 1 of 2026-11-21 re-planned on the team rig (stock arm, measured housing): the EXECUTED stream, every tick, against every piece NOT in the move ----------------------
GAME1 = "Nf3 g6 d4 Bg7 c4 Nf6 Nc3 O-O".split()
NON_TARGET_FLOOR_MM = 0.6                       # motion.MIN_CLEAR: the planner's own floor on every planned path


def _game1_clearance(san, mu=0.8):
    from real import clr_measure
    from ik_chess import motion
    b = chess.Board()
    for t in GAME1:
        mv = b.parse_san(t)
        if t == san and b.turn == chess.BLACK:
            break
        b.push(mv)
    old, motion.DIRECT_BUDGET_S = motion.DIRECT_BUDGET_S, 1e9          # deterministic planning (the wall-clock cap makes plans load-dependent; #167)
    try:
        s = _session(mu)
        plan = s.twin.plan_move(b, mv, s._sim_q.copy(), None)
        assert plan.ok, plan.why
        res, _ = clr_measure.measure(s.twin, plan, b, mv)
    finally:
        motion.DIRECT_BUDGET_S = old
    return res


GAME1_CASES = [
    pytest.param("g6", id="game1-g6"),
    pytest.param("Bg7", id="game1-Bg7"),
    pytest.param("Nf6", id="game1-Nf6-housing-0.3mm-from-h7"),
    pytest.param("O-O", id="game1-O-O-release-jaw-in-g7-bishop"),
]


@pytest.mark.parametrize("san", GAME1_CASES)
def test_game1_no_other_piece_comes_within_the_planners_floor(san):
    res = _game1_clearance(san)
    assert res["non_min_mm"] >= NON_TARGET_FLOOR_MM, (res["non_min_mm"], res["non_piece"], res["non_part"], res["non_phase"], res["ticks_non_below_0p6"])


def test_game1_castle_housing_stays_5mm_from_the_shoulder_the_whole_stream():
    """The team's game 1 e8g8 stopped with 'tracking error 17.1 deg' (#189, #190): the wrist-camera housing against the shoulder housing, torque still on (a mechanical block, not #141's overload).
    Re-planned on this planner: the housing's distance to the base/shoulder/upper/lower arm, every tick of the executed stream, must stay >= 5 mm (the planner's own self margin)."""
    res = _game1_clearance("O-O")
    assert res["housing_arm_mm"] >= 5.0, res["housing_arm_mm"]
