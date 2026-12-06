"""#261/#391: the believed in-jaw pose must be able to take a per-piece, per-pad expected z slip (ik_chess/in_jaw_slip.py) and a value measured at grasp (Motion.set_in_jaw_slip_z).
Today a held knight hangs 1.0-1.4 mm lower in the jaws than believed after the carry, so the put-down command is that much below where the arm can go: at the release start the TCP stands
0.7-0.9 mm ABOVE the commanded height (a preload). The table is empty (numbers come from contact's #368 sweep); these tests feed the interface a test-chosen value and check the mechanism.
1. with the knight's slip set to the measured -1.05 mm the put-down overshoot is <= 0.3 mm (fails before the interface existed);
2. the pawn contrast is unchanged by a knight entry;
3. WITHOUT any table entry the overshoot is still the uncorrected 0.7+ mm: strict xfail naming #391 (flips, and must be removed, when the table lands)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case  # noqa: E402
from simtest import runner as RN, trace as TR  # noqa: E402
import test_matrix_smoke as T  # noqa: E402


def _overshoot_mm(monkeypatch, cell, move, slip_table):
    monkeypatch.setenv("IK_WRIST_HW", "1")
    from ik_chess import in_jaw_slip
    monkeypatch.setattr(in_jaw_slip, "SLIP_Z_M", dict(slip_table))
    arm, board, pset, near_gap, riser = T.CELLS[cell]
    sq, border, hinge, thick = T.BOARDS[board]
    fen, uci = T.MOVES[move]
    case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=False))
    w, mo, pl, b = RN.build(case)
    sk = pl.skills if hasattr(pl, "skills") else [mo]
    tr = TR.attach(w, sk, 3, pl)
    res = pl.play(b, case.move)
    assert res.ok, f"{cell} {move}: {res.why}"
    a = tr.arrays()
    z = a["tcp"][:, 2]
    g = a["q_cmd"][:, 5]
    held = np.array([h is not None for h in tr.held])
    opening = np.concatenate([[False], np.diff(g) > 1e-4])
    js = np.flatnonzero(opening[1:] & ~opening[:-1] & held[:-1]) + 1
    zc = np.array([float(sk[0].kin.fk(q[:5])[0][2]) for q in a["q_cmd"]])
    assert len(js), "no release found in the trace"
    return 1000 * float(z[js[0]] - zc[js[0]])          # the FIRST opening that began while held (a later re-opening of the jaw is not the put-down)


@pytest.mark.xfail(strict=True, raises=AssertionError, reason="#525: long-b57-warAdmiral knight_f3 has no IK for any yaw/tilt on GitHub from the #421 re-land on (red at 080a575c itself); root cause not traced")
def test_expected_slip_corrects_the_knight_put_down_overshoot(monkeypatch):
    over = _overshoot_mm(monkeypatch, "long-b57-warAdmiral", "knight_f3", {("N", None): -0.00105})
    assert over <= 0.3, f"put-down overshoot {over:.2f} mm with the knight slip -1.05 mm in the believed pose"


def test_a_knight_entry_leaves_the_pawn_alone(monkeypatch):
    base = _overshoot_mm(monkeypatch, "long-b57-warAdmiral", "pawn_e4", {})
    with_n = _overshoot_mm(monkeypatch, "long-b57-warAdmiral", "pawn_e4", {("N", None): -0.00105})
    assert abs(base - with_n) < 1e-6


@pytest.mark.xfail(strict=True, raises=AssertionError, reason="#391: the per-piece, per-pad in-jaw slip table is empty until contact's #368 sweep lands")
def test_default_table_corrects_the_knight_overshoot(monkeypatch):
    over = _overshoot_mm(monkeypatch, "long-b57-warAdmiral", "knight_f3", {})
    assert over <= 0.3, f"uncorrected put-down overshoot {over:.2f} mm"
