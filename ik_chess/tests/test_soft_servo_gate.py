"""#414: soft-servo-loop gate cells (IK_SERVO=ff: kp 20 and kp 9 N.m/rad, the real STS3215 at P16 lags like kp 9; inverse-dynamics feed-forward on). Run from ik_chess/ in the same process as the
stiff cells: the environment is read when the world is built (test_servo_env.py).
- long arm, 57 mm warAdmiral, white e2e4 at kp 20 and 9 and g1f3 at kp 20 pass (dibs 9938); g1f3 at kp 9 is a second REAL failure (strict xfail, #414).
- stock arm, team 27 mm measured set, e2e4: a REAL failure, strict xfail naming #414: the sim's tracking monitor (`Servo._monitor`: TCP within max(3 mm floor, planned clearance - 2 mm) of the plan) trips in
  the approach to the grasp, 4.2 mm at kp 20 and 4.15 mm at kp 9, where the stiff default peaks at 2.64 mm. The 3 mm floor stays; the lag-referenced guard waits for the real lag (#141, #400 D)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case, run_case  # noqa: E402
import test_matrix_smoke as T  # noqa: E402


def _case(cell, move):
    arm, board, pset, near_gap, riser = T.CELLS[cell]
    sq, border, hinge, thick = T.BOARDS[board]
    fen, uci = T.MOVES[move]
    return Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=False))


def _run(cell, move, kp, monkeypatch):
    monkeypatch.setenv("IK_WRIST_HW", "1")
    monkeypatch.setenv("IK_SERVO", "ff")
    monkeypatch.setenv("IK_SERVO_KP", str(kp))
    res = run_case(_case(cell, move), invariants=[])
    assert res.ok, f"{cell} {move} soft loop kp {kp}: {res.summary()}"


_KNIGHT_KP9 = pytest.mark.xfail(strict=True, reason="#414: long arm g1f3 at kp 9 trips the tracking monitor (TCP 3.7 mm off the plan, limit 3.2 mm, 182 ticks; dibs 9938); passes at kp 20")


@pytest.mark.parametrize("move,kp", [("pawn_e4", 20), ("pawn_e4", 9), ("knight_f3", 20), pytest.param("knight_f3", 9, marks=_KNIGHT_KP9)])
def test_long_arm_moves_complete_under_the_soft_loop(move, kp, monkeypatch):
    _run("long-b57-warAdmiral", move, kp, monkeypatch)


@pytest.mark.xfail(strict=True, reason="#414: stock arm e2e4 trips the 3 mm tracking floor under the soft loop (TCP 4.2 mm off the plan in the approach)")
@pytest.mark.parametrize("kp", [20, 9])
def test_stock_arm_e2e4_under_the_soft_loop(kp, monkeypatch):
    _run("stock-team27-measured", "pawn_e4", kp, monkeypatch)
