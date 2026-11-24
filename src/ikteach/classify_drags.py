"""Classify every drag (> gate mm) of a game: where does the motion of a released piece come from?
  (a) nudge:   the ply carries an injected 'nudge' perturbation applied to this very piece (gen_games.py logs it in <prefix>_perturb.json)
  (b) recentre: the drag window ends in a grasp of the same piece that the board scan asked for (an 'adjust' / "j'adoube" event on that piece
                between the release and that grasp): the piece moved while the planner was re-centring it (the jaw closing on it)
  (c) unintended: everything else (a neighbour pushed or a piece dragged by the retreating jaw; the window ends at the ply's end or at a
                grasp that is not a re-centre)
Same window definition as touch_games.py (0.3 s after the release until the next grasp of that piece or the end of the ply).

  python classify_drags.py --ik-root <ik_chess dir> --prefix chunk05/g015 [--gate 0.5]
"""
import argparse
import json
import pickle
import sys
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--ik-root", type=Path, required=True)
ap.add_argument("--prefix", type=Path, required=True)
ap.add_argument("--gate", type=float, default=0.5)
a = ap.parse_args()
sys.path.insert(0, str(a.ik_root))
from ik_chess import scene  # noqa: E402

pre = str(a.prefix)
z = np.load(pre + ".trace.npz", allow_pickle=False)
meta = pickle.loads(z["meta"].tobytes())
model, mm = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
adr = {n: model.joint(model.body(n).jntadr[0]).qposadr[0] for n in mm["piece_start"]}
q, plyarr = z["q"], z["ply"]
ev = json.loads(str(z["events"]))
pert = json.load(open(pre + "_perturb.json"))["plies"]
rows = []
for p in sorted(set(int(x) for x in plyarr if x > 0)):
    fr = np.flatnonzero(plyarr == p)
    f0, f1 = int(fr[0]), int(fr[-1])
    evp = [e for e in ev if f0 <= e["frame"] <= f1]
    gr = [e for e in evp if e["piece"] and e["type"] in ("grasp", "release")]
    for i, e in enumerate(gr):
        if e["type"] != "release":
            continue
        nxt_ev = next((x for x in gr[i + 1:] if x["piece"] == e["piece"] and x["type"] == "grasp"), None)
        nxt = nxt_ev["frame"] if nxt_ev else f1
        ad = adr[e["piece"]]
        fb = min(e["frame"] + 4, nxt)
        d = float(np.linalg.norm(q[fb:nxt + 1, ad:ad + 2] - q[fb][ad:ad + 2], axis=1).max() * 1000) if nxt > fb else 0.0
        if d <= a.gate:
            continue
        adjust = [x for x in evp if x["type"] == "adjust" and x["piece"] == e["piece"] and e["frame"] <= x["frame"] <= nxt]
        pj = pert.get(str(p))
        if pj and pj["type"] == "nudge" and not adjust and abs(d - pj["mm"]) < 2.5:
            cls, why = "a", f"injected nudge {pj['mm']} mm on this ply"
        elif adjust and nxt_ev is not None:
            cls, why = "b", f"re-centre of {e['piece']} ({adjust[0]['text']!r}) grasped at frame {nxt}"
        else:
            cls, why = "c", "window ends at " + ("a non-re-centre grasp" if nxt_ev else "the end of the ply") + (f"; ply has a {pj['type']} perturbation" if pj else "")
        rows.append(dict(ply=p, piece=e["piece"], f0=fb, f1=nxt, mm=round(d, 2), cls=cls, why=why, san=None))
sans = {x["ply"]: x["san"] for x in json.load(open(pre + "_log.json"))["plies"]}
for r in rows:
    r["san"] = sans.get(r["ply"])
    print(f"ply {r['ply']:>2} {r['san']:<6} {r['piece']:<6} frames {r['f0']}-{r['f1']} {r['mm']:>5} mm  ({r['cls']}) {r['why']}")
from collections import Counter
print("SPLIT", dict(Counter(r["cls"] for r in rows)), "in plies", len({r["ply"] for r in rows}))
json.dump(rows, open(pre + "_drags.json", "w"), indent=1)
