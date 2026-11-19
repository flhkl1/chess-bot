"""After each release: how far does the piece just released move while the arm leaves it (release frame -> end of the next approach/carry segment)?
python leave_report.py TRACE.npz PLY [PLY ...]   (the 0.3 mm leave-the-piece clearance tolerance is justified only if nothing moves more than 0.5 mm)"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
z = np.load(sys.argv[1], allow_pickle=True)
q, plyarr = z["q"], z["ply"]
ev = json.loads(str(z["events"]))
plans = json.loads(str(z["plan"]))
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.25, knight_tidy=True)
worst = 0.0
for ply in [int(x) for x in sys.argv[2:]]:
    rel = [e for e in ev if e["type"] == "release" and plyarr[min(e["frame"], len(plyarr) - 1)] == ply]
    segs = sorted([p for p in plans if p.get("ply") == ply], key=lambda p: p["f0"])
    for e in rel:
        nxt = next((s for s in segs if s["f0"] >= e["frame"] and s["kind"] in ("approach", "carry")), None)
        f1 = nxt["f1"] if nxt else min(e["frame"] + 40, len(q) - 1)
        a = w.qadr[e["piece"]]
        d = np.linalg.norm(q[e["frame"]:f1 + 1, a:a + 3] - q[e["frame"]][a:a + 3], axis=1).max() * 1000
        worst = max(worst, d)
        print(f"ply {ply} release of {e['piece']} at frame {e['frame']} -> end of next {nxt['kind'] if nxt else 'window'} (frame {f1}): moved {d:.2f} mm")
print(f"WORST movement of a just-released piece: {worst:.2f} mm (tolerance justified if <= 0.5)")
