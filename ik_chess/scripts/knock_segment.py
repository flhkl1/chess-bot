"""Which segment first moves a piece that is not being handled?  python knock_segment.py TRACE.npz PLY [thr_mm=2]
prints the first frame where a non-handled piece moved, the plan segment / event window it lies in, the arm TCP there and the pieces that moved."""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
z = np.load(sys.argv[1], allow_pickle=True)
ply = int(sys.argv[2]); thr = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
q, plyarr = z["q"], z["ply"]
ev = json.loads(str(z["events"]))
plans = [p for p in json.loads(str(z["plan"])) if p.get("ply") == ply]
border = float(sys.argv[4]) if len(sys.argv) > 4 else 0.015
pset = sys.argv[5] if len(sys.argv) > 5 else "dgt_plastic_95"
L = layout_for(0.057, "long", two_robots=True, border=border, piece_set=pset)
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
fr = np.flatnonzero(plyarr == ply)
f0, f1 = fr[0], fr[-1]
handled = {e["piece"] for e in ev if f0 <= e["frame"] <= f1 and e["type"] in ("grasp", "release") and e["piece"]}
base = {n: q[f0][a:a + 3].copy() for n, a in w.qadr.items()}
first = None
for f in range(f0, f1 + 1):
    mv = [n for n, a in w.qadr.items() if n not in handled and np.linalg.norm(q[f][a:a + 3] - base[n]) * 1000 > thr]
    if mv:
        first = f; break
print("handled this ply:", sorted(handled))
print("ply frames", f0, f1, "events:", [(e["type"], e["frame"], e["piece"]) for e in ev if f0 <= e["frame"] <= f1 and e["type"] in ("grasp", "release", "press", "home")])
if first is None:
    print("no non-handled piece moved more than", thr, "mm"); sys.exit()
seg = [p for p in plans if p["f0"] <= first <= p["f1"]]
print("FIRST knock frame", first, "(of", f1, ") pieces moved:", mv)
print("segment:", [(p["kind"], p["robot"], p["f0"], p["f1"]) for p in seg] or "no plan segment covers it (between segments: gripper/press/wait motion)")
prev = [p for p in plans if p["f1"] < first][-1:]
print("previous segment:", [(p["kind"], p["robot"], p["f0"], p["f1"]) for p in prev])
for p in seg:
    kin = w.kins[p["robot"]]; qa = w.meta["robots"][p["robot"]]["qadr"][:5]
    tcp = kin.fk(q[first][qa])[0]
    print("arm", p["robot"], "TCP at the first knock (world, m):", np.round(tcp, 3), " moved piece positions:", {n: np.round(q[first][w.qadr[n]:w.qadr[n] + 3], 3).tolist() for n in mv[:3]})
