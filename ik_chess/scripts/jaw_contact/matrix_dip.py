"""The matrix cell stock-team27-black castle_O-O fails the invariant no_release_dip on the stiff-pad train (0.12 mm against the gate 0.1 mm) and passes on the soft baseline. How big is the dip on each tree?
Runs the test's own case with the gate set to 0 so EVERY dip after a release is reported with its value (and tick). JC_ROOT = the frozen tree. Prints MD json lines."""
import os, sys, json
from pathlib import Path
ROOT = Path(os.environ["JC_ROOT"])
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/tests"))
import test_matrix_smoke as T
from simtest.cases import Case
from simtest.runner import run_case
from simtest.invariants import Gates
cell, move = sys.argv[1], sys.argv[2]
arm, board, pset, near_gap, riser = T.CELLS[cell]
long_arm = arm.startswith("ext:")
if long_arm:
    os.environ["IK_WRIST_HW"] = "1"
sq, border, hinge, thick = T.BOARDS[board]
fen, uci = (T.BLACK_MOVES if cell.endswith("black") else T.MOVES)[move]
case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
            extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=not long_arm))
g = Gates(release_dip=0.0)
res = run_case(case, gates=g, pre_play=lambda w, sk, pl: T._camera_hardware_present(w, long_arm))
dips = [(v.name, v.msg, v.tick, round(float(v.value) * 1000, 3)) for v in res.violations if v.name == "no_release_dip"]
other = [(v.name, v.msg[:100]) for v in res.violations if v.name != "no_release_dip"]
print("MD", json.dumps(dict(tree=ROOT.name, cell=cell, move=move, dips_mm=dips, other_violations=other, error=res.error)), flush=True)
