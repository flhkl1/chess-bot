"""#261: the held knight is lowered ~0.8 mm further than the arm can go (it stands higher in the jaws than the believed pose), so the arm presses it onto the board and the TCP drops 0.9-1.1 mm
when the jaw opens (invariant no_release_dip, gate 0.1 mm). The put-down must release the preload before the jaw opens. Long arm, 57 mm warAdmiral and 45 mm club3in, g1f3."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case, run_case  # noqa: E402
import test_matrix_smoke as T  # noqa: E402


@pytest.mark.parametrize("cell", ["long-b57-warAdmiral", "long-b45-club3in"])
def test_knight_release_does_not_dip(cell, monkeypatch):
    monkeypatch.setenv("IK_WRIST_HW", "1")
    arm, board, pset, near_gap, riser = T.CELLS[cell]
    sq, border, hinge, thick = T.BOARDS[board]
    fen, uci = T.MOVES["knight_f3"]
    case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=False))
    res = run_case(case, invariants=["no_release_dip"])
    assert res.ok, f"{cell}: the move did not complete: {res.summary()}"
    assert not res.violations, f"{cell}: {res.summary()}"
