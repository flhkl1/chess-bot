"""Where does the numba solver's run first differ from the numeric solver's in the release-slide scenario that fails with numba (tests/test_release_slide.py, prelude e2e4)? (#367, diagnosis)
Records every Kin.solve call of the move in both runs and aligns them by call index: the first call whose INPUTS differ, the first whose acceptance differs, the largest output difference.
usage: trace_div_numba.py [UCI=e2e4]"""
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

from ik_chess import ik_numba as N  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

uci = sys.argv[1] if len(sys.argv) > 1 else "e2e4"
NUMERIC = getattr(Kin, "solve_numeric", None) or Kin.solve


def _stack():
    out, f = [], sys._getframe(2)
    while f is not None and len(out) < 10:
        out.append(f.f_code.co_name)
        f = f.f_back
    return out


def run(which):
    inner = {"fd": NUMERIC, "numba": N.solve}[which]
    rec = []

    def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        r = inner(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        rec.append((np.array(p, float), float(yaw_j), float(tilt_deg), np.array(q0, float), np.array(r[0]), r[1], r[2], r[3], sys._getframe(1).f_code.co_name, "<-".join(_stack())))
        return r
    Kin.solve = solve
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    r, _ = pl.play_with_retries(b, chess.Move.from_uci(uci), 3)
    Kin.solve = inner
    print(which, "ok", r.ok, getattr(r, "why", "")[:100], "solve calls", len(rec), flush=True)
    return rec


A, B = run("fd"), run("numba")
acc = lambda e: e[5] < 6e-4 and e[6] < 2.0 and abs(e[7]) < 0.07
first_in = first_acc = None
worst, worst_i = 0.0, None
first_big = None
n = min(len(A), len(B))
for i in range(n):
    a, b = A[i], B[i]
    din = max(np.abs(a[0] - b[0]).max(), abs(a[1] - b[1]), abs(a[2] - b[2]), np.abs(a[3] - b[3]).max())
    if first_in is None and din > 1e-12:
        first_in = i
        print(f"FIRST call with different inputs: #{i} ({a[8]} vs {b[8]}), input diff {din:.3e}; previous call: acc fd {acc(A[i - 1]) if i else None} numba {acc(B[i - 1]) if i else None}, output diff {np.abs(A[i-1][4]-B[i-1][4]).max() if i else None}, caller {A[i-1][8] if i else None}", flush=True)
    if first_acc is None and acc(a) != acc(b):
        first_acc = i
        print(f"FIRST acceptance difference: call #{i} caller {a[8]}: fd (e,te,he)=({a[5]:.2e},{a[6]:.3f},{a[7]:.3f}) acc {acc(a)}  numba ({b[5]:.2e},{b[6]:.3f},{b[7]:.3f}) acc {acc(b)}; input diff {din:.2e}", flush=True)
    if first_big is None and din > 1e-6:
        first_big = i
        print(f"FIRST call with inputs differing by more than 1e-6: #{i}, diff {din:.3e}; fd stack {a[9]}; numba stack {b[9]}; previous call #{i-1}: fd out-err (e,te,he)=({A[i-1][5]:.2e},{A[i-1][6]:.3f},{A[i-1][7]:.3f}) numba ({B[i-1][5]:.2e},{B[i-1][6]:.3f},{B[i-1][7]:.3f}), output diff {np.abs(A[i-1][4]-B[i-1][4]).max():.3e}, iters-limited accept fd {acc(A[i-1])} numba {acc(B[i-1])}", flush=True)
    if first_in is None:
        d = float(np.abs(a[4] - b[4]).max())
        if d > worst:
            worst, worst_i = d, i
print(f"calls fd {len(A)} numba {len(B)}; before the first input difference the largest output difference is {worst:.3e} (call {worst_i}); first_in {first_in} first_acc {first_acc}", flush=True)
