"""Play a few matrix_smoke cells and print one JSON line of every CaseResult field except wall time (used by tests/test_ik_speedups_gate.py in two interpreters, speedup flags off and on):
    python -m simtest.gate_cells"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
import test_matrix_smoke as T  # noqa: E402
from simtest import Case, run_case  # noqa: E402

CELLS = [("stock-team27-measured", "pawn_e4"), ("stock-team27-measured", "castle_O-O"), ("long-b57-uscf", "knight_f3"),
         ("long-b57-warAdmiral", "capture_exd5"), ("long-b45-club3in", "castle_O-O"), ("stock-team27-black", "knight_c6")]


def main():
    import os
    recs = []
    for cell, move in CELLS:
        arm, board, pset, near_gap, riser = T.CELLS[cell]
        long_arm = arm.startswith("ext:")
        if long_arm:
            os.environ["IK_WRIST_HW"] = "1"
        else:
            os.environ.pop("IK_WRIST_HW", None)
        sq, border, hinge, thick = T.BOARDS[board]
        fen, uci = (T.BLACK_MOVES if cell.endswith("black") else T.MOVES)[move]
        case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                    extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=not long_arm))
        r = run_case(case)
        recs.append(dict(cell=cell, move=move, ok=r.ok, violations=[repr(v) for v in r.violations], metrics=repr(sorted(r.metrics.items())), digest=r.digest, summary=r.summary(),
                         error=getattr(r, "error", None)))
    print(json.dumps(recs))


if __name__ == "__main__":
    main()
