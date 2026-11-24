"""Trace-based touch metrics for every game, valid for ANY planner pin (the arbiter's UNTOUCHED_CONTACT / DISPLACED read log fields that
older pins do not write). Ported from ik-chess `scripts/touch_report.py` but with the layout and piece-set of the trace itself:

  per ply: the maximum displacement (mm) over the ply's frames of every piece that was NOT handled in that ply (handled = pieces with a
  grasp or release event in the ply, plus the captured piece, which has its own grasp event), and DRAG: a piece released in the ply that moves
  more than `gate` mm between 0.3 s after its release and its next grasp / the end of the ply (the first 0.3 s are settling).
Writes <prefix>_touch.json = {gate, plies: {ply: {nontarget_max_mm, nontarget_piece, drag: [[piece, mm]]}}, settle_median_mm}.

  python touch_games.py --ik-root <ik_chess dir> [--gate 0.5] --prefix chunk05/g010 chunk05/g011 ...
"""
import argparse
import json
import pickle
import sys
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--ik-root", type=Path, required=True)
ap.add_argument("--gate", type=float, default=0.5)
ap.add_argument("--prefix", type=Path, nargs="+", required=True)
a = ap.parse_args()
sys.path.insert(0, str(a.ik_root))
from ik_chess import scene  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))

for pre in a.prefix:
    import rigsupport
    rigsupport.register_for(pre)
    z = np.load(str(pre) + ".trace.npz", allow_pickle=False)
    pf = Path(str(pre) + "_perturb.json")
    pert = json.load(open(pf))["plies"] if pf.exists() else {}
    meta = pickle.loads(z["meta"].tobytes())
    model, mm = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
    adr = {n: model.joint(model.body(n).jntadr[0]).qposadr[0] for n in mm["piece_start"]}
    q, plyarr = z["q"], z["ply"]
    ev = json.loads(str(z["events"]))
    out, settle = {}, []
    for p in sorted(set(int(x) for x in plyarr if x > 0)):
        fr = np.flatnonzero(plyarr == p)
        f0, f1 = int(fr[0]), int(fr[-1])
        evp_all = [e for e in ev if f0 <= e["frame"] <= f1]
        evp = [e for e in evp_all if e["piece"] and e["type"] in ("grasp", "release")]
        handled = {e["piece"] for e in evp}
        worst, worst_n = 0.0, None
        for n, ad in adr.items():
            if n in handled:
                continue
            d = float(np.linalg.norm(q[f0:f1 + 1, ad:ad + 3] - q[f0][ad:ad + 3], axis=1).max() * 1000)
            if d > worst:
                worst, worst_n = d, n
        drag = []
        for i, e in enumerate(evp):
            if e["type"] != "release":
                continue
            nxt = next((x["frame"] for x in evp[i + 1:] if x["piece"] == e["piece"] and x["type"] == "grasp"), f1)
            ad = adr[e["piece"]]
            fb = min(e["frame"] + 4, nxt)
            d = float(np.linalg.norm(q[fb:nxt + 1, ad:ad + 2] - q[fb][ad:ad + 2], axis=1).max() * 1000) if nxt > fb else 0.0
            if fb > e["frame"]:
                settle.append(float(np.linalg.norm(q[e["frame"] + 1:fb + 1, ad:ad + 2] - q[e["frame"]][ad:ad + 2], axis=1).max() * 1000))
            if d > a.gate:
                adjust = [x for x in evp_all if x["type"] == "adjust" and x["piece"] == e["piece"] and e["frame"] <= x["frame"] <= nxt]
                nxt_is_grasp = any(x["piece"] == e["piece"] and x["type"] == "grasp" and x["frame"] == nxt for x in evp[i + 1:])
                pj = pert.get(str(p))
                if pj and pj["type"] == "nudge" and not adjust and abs(d - pj["mm"]) < 2.5:
                    cls = "a"                                   # the injected nudge perturbation itself
                elif adjust and nxt_is_grasp:
                    cls = "b"                                   # the board scan's own re-centring of this piece (deliberate, corrective)
                else:
                    cls = "c"                                   # unintended: neighbour pushed / dragged by the retreating jaw
                drag.append([e["piece"], round(d, 2), cls])
        out[p] = dict(nontarget_max_mm=round(worst, 3), nontarget_piece=worst_n, drag=drag)
    json.dump(dict(gate=a.gate, plies=out, settle_median_mm=float(np.median(settle)) if settle else None), open(str(pre) + "_touch.json", "w"))
    bad = [p for p, v in out.items() if v["nontarget_max_mm"] > a.gate]
    dr = [p for p, v in out.items() if v["drag"]]
    cls = {c: sum(1 for v in out.values() for d in v["drag"] if d[2] == c) for c in "abc"}
    print(f"{Path(pre).parent.name}/{Path(pre).name}: {len(out)} plies; non-target moved > {a.gate} mm in {len(bad)} ({bad[:12]}); drag in {len(dr)} ({dr[:12]}); classes {cls}", flush=True)
