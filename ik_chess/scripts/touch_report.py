"""Touch metric from a trace: for every ply, the maximum displacement (mm, over all frames of the ply) of every piece that was NOT handled in that ply
(handled = pieces with a grasp event in the ply, plus the captured piece).  Gate: every non-target piece displaced at most 0.5 mm, zero touches.
   python touch_report.py TRACE.npz [--gate 0.5]"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
z = np.load(sys.argv[1], allow_pickle=True)
gate = float(sys.argv[sys.argv.index("--gate") + 1]) if "--gate" in sys.argv else 0.5
q, plyarr = z["q"], z["ply"]
ev = json.loads(str(z["events"]))
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.25, knight_tidy=True)
adr = {n: w.qadr[n] for n in w.names}
plies = sorted(set(int(p) for p in plyarr if p > 0))
bad = []
worst = 0.0
for p in plies:
    fr = np.flatnonzero(plyarr == p)
    f0, f1 = fr[0], fr[-1]
    handled = {e["piece"] for e in ev if f0 <= e["frame"] <= f1 and e["type"] in ("grasp", "release") and e["piece"]}
    base = {n: q[f0][a:a + 3].copy() for n, a in adr.items()}
    mx = {}
    for n, a in adr.items():
        if n in handled:
            continue
        d = np.linalg.norm(q[f0:f1 + 1, a:a + 3] - base[n], axis=1).max() * 1000
        mx[n] = d
    n_, d_ = max(mx.items(), key=lambda t: t[1])
    worst = max(worst, d_)
    if d_ > gate:
        bad.append((p, n_, round(d_, 2), sorted([(n, round(v, 1)) for n, v in mx.items() if v > gate], key=lambda t: -t[1])[:4]))
print(f"plies {len(plies)}; non-target pieces displaced more than {gate} mm in {len(bad)} plies; worst {worst:.1f} mm")
for b in bad[:40]:
    print("  ply", b[0], "worst", b[1], b[2], "mm; others", b[3])
