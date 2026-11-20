"""One board check at one recorded frame (issue #112 debugging): python t_scan_frame.py TRACE.npz FRAME "Nf3 Nf6" [--arm long --piece-set polyhaven_staunton --border 0.025 --seed 7 --offset 0.1]
Prints, for every non-knight piece with a scan estimate, the scan offset (mm, sigma, conf) against the true offset; selected = the ScanPolicy decision."""
import sys
from pathlib import Path
import chess, mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.world import SimWorld
from ik_chess.boardscan import BoardScan, ScanPolicy
def opt(n, d): return type(d)(sys.argv[sys.argv.index(n) + 1]) if n in sys.argv else d
z = np.load(sys.argv[1], allow_pickle=True); fr = int(sys.argv[2]); sans = sys.argv[3].split()
arm, ps, bd, sd, off = opt("--arm", "long"), opt("--piece-set", "polyhaven_staunton"), opt("--border", 0.025), opt("--seed", 7), opt("--offset", 0.1)
L = layout_for(default_square(arm), arm, two_robots=True, border=bd, piece_set=ps)
w = SimWorld(L, seed=sd, arm=arm, offset_frac=off, knight_tidy=True)
w.d.qpos[:] = z["q"][fr]; mujoco.mj_forward(w.m, w.d)
b = chess.Board()
for s in sans: b.push_san(s)
sc = BoardScan(w, seed=sd); est = sc.scan(b)
pol = ScanPolicy(square_mm=L.square * 1000); sel = [sq for sq, _ in pol.select(est)]
occ = w.truth_squares()
print(f"trigger {pol.thresh_mm:.1f} mm; selected (cap {pol.max_n}): {sel}")
print("sq  piece   true_mm  scan_mm  sigma conf  err_mm  sel")
for sq, nm in sorted(occ.items(), key=lambda t: -np.hypot(*((w.pos(t[1])[:2] - L.square_xy(t[0])) * 1000))):
    e = est.get(sq)
    if e is None: continue
    tv = (w.pos(nm)[:2] - L.square_xy(sq)) * 1000
    print(f"{sq:>3} {nm:>7} {np.hypot(*tv):7.1f} {e['magnitude_mm']:8.1f} {e['sigma_mm']:6.1f} {e['conf']:4.2f} {np.hypot(e['dx_mm'] - tv[0], e['dy_mm'] - tv[1]):7.1f}  {'*' if sq in sel else ''}")
