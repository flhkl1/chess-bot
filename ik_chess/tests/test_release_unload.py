"""#261: the held knight is lowered ~0.8 mm further than the arm can go (it stands higher in the jaws than the believed pose), so the arm presses it onto the board and the TCP drops 0.9-1.1 mm
when the jaw opens (invariant no_release_dip, gate 0.1 mm). The put-down must release the preload before the jaw opens, through the normal command path (the command raised by the measured overshoot,
so the servo keeps its holding torque: a soft real servo would sink under a command equal to the present joints). Long arm, 57 mm warAdmiral and 45 mm club3in, g1f3, and a pawn cell as the
contrast; with the default stiff actuators and with the soft loop (IK_SERVO=ff, #111: kp 20 + inverse-dynamics feed-forward, nearer the real STS3215 at P16)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case, run_case  # noqa: E402
import test_matrix_smoke as T  # noqa: E402


@pytest.mark.parametrize("servo", ["", "ff"])
@pytest.mark.parametrize("cell,move", [("long-b57-warAdmiral", "knight_f3"), ("long-b45-club3in", "knight_f3"), ("long-b57-warAdmiral", "pawn_e4")])
def test_release_does_not_dip(cell, move, servo, monkeypatch):
    monkeypatch.setenv("IK_WRIST_HW", "1")
    if servo:
        monkeypatch.setenv("IK_SERVO", servo)
    else:
        monkeypatch.delenv("IK_SERVO", raising=False)
    arm, board, pset, near_gap, riser = T.CELLS[cell]
    sq, border, hinge, thick = T.BOARDS[board]
    fen, uci = T.MOVES[move]
    case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=False))
    res = run_case(case, invariants=["no_release_dip"])
    assert res.ok, f"{cell} {move} servo={servo!r}: the move did not complete: {res.summary()}"
    assert not res.violations, f"{cell} {move} servo={servo!r}: {res.summary()}"
