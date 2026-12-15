"""#261: the held knight's in-jaw tilt margin (HELD_MARGIN_MM, 3 mm) belongs to the KNIGHT's own clearance, not to the arm. On the 57 mm board with the long arm
(wood_war_admiral_44) the gripper housing starts 3.1 mm from the h1 rook at the pick-up pose, which no transport arc can change; requiring 0.6 + 3.0 mm of the
arm there refused g1f3 ("no clear transport path") with the knight dropped 130 mm from f3. The move must be planned and the knight must end on f3."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402
from simtest import Case  # noqa: E402
from simtest import runner as RN  # noqa: E402
import test_matrix_smoke as T  # noqa: E402


def test_long_arm_b57_knight_g1f3_is_planned_and_lands_on_f3(monkeypatch):
    monkeypatch.setenv("IK_WRIST_HW", "1")
    arm, board, pset, near_gap, riser = T.CELLS["long-b57-warAdmiral"]
    sq, border, hinge, thick = T.BOARDS[board]
    fen, uci = T.MOVES["knight_f3"]
    case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=False))
    w, mo, pl, b = RN.build(case)
    res = pl.play(b, case.move)
    assert res.ok, f"g1f3 refused in {res.phase}: {res.why}"
    p = np.asarray(w.pos("w_N_0"), float)
    f3 = np.asarray(w.L.square_xy("f3"), float)
    assert np.linalg.norm(p[:2] - f3[:2]) < 0.010, f"knight ends {1000 * np.linalg.norm(p[:2] - f3[:2]):.1f} mm from f3"
