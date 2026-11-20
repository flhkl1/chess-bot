"""Where does a re-centring grasp-and-place lose its accuracy? (issue #112)  python t_trace_piece.py TRACE.npz PIECE SQ [--arm long --piece-set polyhaven_staunton --border 0.025 --seed 7 --offset 0.1]
For the announce..release window of PIECE's j'adoube on SQ: the piece's offset from the square centre (mm), its height above the board (mm) and tilt (deg) at the
announce, just before the grasp, 12 frames after it (lifted?), just before the release, just after, and 40 and 80 frames after it; plus the plan segments in the window."""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.world import SimWorld
def opt(n, d): return type(d)(sys.argv[sys.argv.index(n) + 1]) if n in sys.argv else d
z = np.load(sys.argv[1], allow_pickle=True); piece, sq = sys.argv[2], sys.argv[3]
arm, ps, bd, sd, off = opt("--arm", "long"), opt("--piece-set", "polyhaven_staunton"), opt("--border", 0.025), opt("--seed", 7), opt("--offset", 0.1)
L = layout_for(default_square(arm), arm, two_robots=True, border=bd, piece_set=ps)
w = SimWorld(L, seed=sd, arm=arm, offset_frac=off, knight_tidy=True)
q = z["q"]; ev = json.loads(str(z["events"])); plans = json.loads(str(z["plan"]))
ann = [e for e in ev if e["piece"] == piece and e["sq"] == sq and e["type"] == "announce"][0]["frame"]
gr = min(e["frame"] for e in ev if e["piece"] == piece and e["type"] == "grasp" and e["frame"] >= ann)
rl = min(e["frame"] for e in ev if e["piece"] == piece and e["type"] == "release" and e["frame"] >= gr)
a = w.qadr[piece]; c = L.square_xy(sq)
def st(f):
    f = min(f, len(q) - 1); p = q[f][a:a + 3]; qq = q[f][a + 3:a + 7]
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (qq[1] ** 2 + qq[2] ** 2), -1, 1)))
    return f"frame {f:5d} off from centre {np.hypot(*((p[:2] - c) * 1000)):5.1f} mm  dx,dy ({(p[0]-c[0])*1000:5.1f},{(p[1]-c[1])*1000:5.1f})  z-board {(p[2]-L.board_top)*1000:5.1f} mm  tilt {tilt:4.1f} deg"
print(f"{piece} on {sq}: announce {ann}, grasp {gr}, release {rl}")
for lab, f in (("announce", ann), ("before grasp", gr - 3), ("grasp +12", gr + 12), ("before release", rl - 3), ("after release", rl + 3), ("release +40", rl + 40), ("release +80", rl + 80)):
    print(f"{lab:>15}: {st(f)}")
print("plan segments in the window:", [(p["kind"], p["f0"] + 0, p["f1"]) for p in plans if p["f1"] >= ann and p["f0"] <= rl + 80 and p["robot"] == 1][:12])
