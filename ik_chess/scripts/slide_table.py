"""Release-slide table by piece type from game traces: for every release event, the max xy displacement (mm) of the released piece from its pose at the
release event until its next grasp or the end of the ply (the arbiter's DISPLACED/drag metric). python slide_table.py LABEL=TRACE.npz [...]"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
adr = {n: w.qadr[n] for n in w.names}
for arg in sys.argv[1:]:
    lab, path = arg.split("=", 1)
    z = np.load(path, allow_pickle=True)
    q, plyarr = z["q"], z["ply"]
    ev = json.loads(str(z["events"]))
    rows = {}
    for p in sorted(set(int(x) for x in plyarr if x > 0)):
        fr = np.flatnonzero(plyarr == p)
        f0, f1 = fr[0], fr[-1]
        evp = [e for e in ev if f0 <= e["frame"] <= f1 and e["piece"] and e["type"] in ("grasp", "release")]
        for i, e in enumerate(evp):
            if e["type"] != "release" or str(e.get("sq", "")).startswith("tray"):
                continue
            nxt = next((x["frame"] for x in evp[i + 1:] if x["piece"] == e["piece"] and x["type"] == "grasp"), f1)
            a = adr[e["piece"]]
            d = np.linalg.norm(q[e["frame"]:nxt + 1, a:a + 2] - q[e["frame"]][a:a + 2], axis=1).max() * 1000 if nxt > e["frame"] else 0.0
            rows.setdefault(e["piece"].split("_")[1], []).append(d)
    print(f"== {lab}: releases {sum(len(v) for v in rows.values())}")
    print("| piece | n | median | p95 | max | > 2 mm |")
    print("|---|---|---|---|---|---|")
    for t in "PNBRQK":
        v = np.array(rows.get(t, []))
        if len(v):
            print(f"| {t} | {len(v)} | {np.median(v):.2f} | {np.percentile(v, 95):.2f} | {v.max():.2f} | {int((v > 2).sum())} |")
