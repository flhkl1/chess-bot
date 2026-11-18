# ruff: noqa: SIM115
"""T5: score a per-square model on the Fenit photos kept by fenit_build.py (ground-truth corners = the dataset keypoints, orientation from the FEN consistency check,
side rule 'lum'). Per elevation bin (estimated from the corners, bins 0-45 / 45-65 / 65-91 deg): squares %, exact boards, occupancy (empty vs piece), colour (white vs
black among squares occupied in both), type (among those with colour right), 95% bootstrap CI over photos.
  dibs run ... python fenit_score.py --arch squares --ckpt results/pieces/real/base/squares/squares.pt --tag base"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, warp_canvas
from infer import decode_board
from pose import nadir_canvas

ap = argparse.ArgumentParser()
ap.add_argument("--arch", default="squares")
ap.add_argument("--ckpt", required=True)
ap.add_argument("--tag", required=True)
ap.add_argument("--gt", default="gt.json")
a = ap.parse_args()
D = "data/pieces/stress/fenit"
G = json.load(open(f"{D}/{a.gt}"))["gt"]
net = make_net(a.arch).cuda().eval()
net.load_state_dict(torch.load(a.ckpt))
rows = []
for st, g in sorted(G.items()):
    im = cv2.imread(f"{D}/img/{st}.jpg")
    c = np.array(g["corners"])
    q, i = canonical_quad(c)
    x = torch.from_numpy(warp_canvas(im, q)).permute(2, 0, 1).float()[None] / 255.0
    x = ((x - 0.5) / 0.25).cuda()
    with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
        if getattr(net, "needs_nadir", False):
            K = np.array([[g["f"], 0, g["W"] / 2], [0, g["f"], g["H"] / 2], [0, 0, 1.0]])
            o = net(x, torch.from_numpy(nadir_canvas(c, K, q))[None].cuda())
        else:
            o = net(x)
    oc = {k: v.float().cpu().numpy()[0] for k, v in o.items()}
    typ, side, occ, cl = decode_board(oc, canvas_perm(i), "lum")
    pred = np.where(typ == 0, 0, typ + 6 * (side == 1))
    rows.append({"id": st, "elev": g["elev"], "y": g["y"], "pred": pred.tolist()})
os.makedirs("results/pieces/real/stress/fenit", exist_ok=True)
json.dump(rows, open(f"results/pieces/real/stress/fenit/fenit_{a.tag}.json", "w"))
rng = np.random.default_rng(0)


def stats(rs):
    if not rs:
        return None
    Y = np.array([r["y"] for r in rs])
    P = np.array([r["pred"] for r in rs])
    ok = (Y == P).mean(1)
    ex = (Y == P).all(1).astype(float)
    B = [rng.integers(0, len(rs), len(rs)) for _ in range(500)]
    ci = lambda v: [100 * float(np.percentile([v[b].mean() for b in B], q)) for q in (2.5, 97.5)]  # noqa: E731
    both = (Y > 0) & (P > 0)
    side_ok = (((Y > 6) == (P > 6)) & both).sum() / max(both.sum(), 1)
    typ_ok = ((((Y - 1) % 6) == ((P - 1) % 6)) & both & ((Y > 6) == (P > 6))).sum() / max((both & ((Y > 6) == (P > 6))).sum(), 1)
    return {"n": len(rs), "squares": 100 * float(ok.mean()), "squares_ci": ci(ok), "exact": int(ex.sum()), "exact_pct": 100 * float(ex.mean()), "exact_ci": ci(ex),
            "occupancy": 100 * float(((Y > 0) == (P > 0)).mean()), "colour": 100 * float(side_ok), "type": 100 * float(typ_ok)}


out = {}
for name, lo, hi in (("all", 0, 91), ("0-45", 0, 45), ("45-65", 45, 65), ("65-91", 65, 91)):
    s = stats([r for r in rows if lo <= r["elev"] < hi])
    out[name] = s
    if s:
        print(f"[{a.tag}] elev {name:6s} n={s['n']:3d} squares {s['squares']:.2f}% (CI {s['squares_ci'][0]:.1f}-{s['squares_ci'][1]:.1f}) exact {s['exact']}/{s['n']} ({s['exact_pct']:.0f}%) occ {s['occupancy']:.1f} colour {s['colour']:.1f} type {s['type']:.1f}")
json.dump(out, open(f"results/pieces/real/stress/fenit/fenit_{a.tag}_stats.json", "w"), indent=1)
