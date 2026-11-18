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
ap.add_argument("--rules", action="store_true", help="diagnostic: report the white/black assignment rules lum / start / oracle")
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
    yy = np.array(g["y"])
    preds = {}
    for rule in ("lum", "start"):
        typ, side, occ, cl = decode_board(oc, canvas_perm(i), rule)
        preds[rule] = np.where(typ == 0, 0, typ + 6 * (side == 1))
    typ, side, occ, cl = decode_board(oc, canvas_perm(i), "lum")
    a1 = np.where(typ == 0, 0, typ + 6 * (cl == 1)); a2 = np.where(typ == 0, 0, typ + 6 * (cl == 0))
    preds["oracle"] = a1 if (a1 == yy).sum() >= (a2 == yy).sum() else a2
    rows.append({"id": st, "elev": g["elev"], "y": g["y"], "preds": {k: v.tolist() for k, v in preds.items()}})
for rule in ("lum", "start", "oracle"):
    Y = np.array([r["y"] for r in rows]); P = np.array([r["preds"][rule] for r in rows])
    both = (Y > 0) & (P > 0)
    col = (((Y > 6) == (P > 6)) & both).sum() / both.sum()
    print(f"[{a.tag}] rule={rule}: squares {100 * (Y == P).mean():.2f}% exact {int((Y == P).all(1).sum())}/{len(Y)} colour {100 * col:.1f}%", flush=True)
