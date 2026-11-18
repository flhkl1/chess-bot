# ruff: noqa: SIM115
"""Evaluate any per-square model (arch string, see crop_models.make_net) on the ChessReD2K TEST photos with ground-truth corners/orientation. Writes an eval dir in the
format real_report.py reads (preds.pkl with ('gt','lum') only, board_rows.json with zero corner error).
  python eval_crops.py --arch dinos-ft-current --ckpt results/.../squares.pt --out results/pieces/real/stress/t2/<name>/eval"""
import argparse
import json
import os
import pickle
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, warp_canvas
from data_real import RealIndex, load
from infer import decode_board, square_forward

from pose import nadir_canvas


def fwd(net, x, corners, K, quad):
    with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
        o = net(x.cuda(), torch.from_numpy(nadir_canvas(corners, K, quad))[None].cuda()) if getattr(net, "needs_nadir", False) else net(x.cuda())
    return {k: v.float().cpu().numpy() for k, v in o.items()}


ap = argparse.ArgumentParser()
ap.add_argument("--arch", required=True)
ap.add_argument("--ckpt", required=True)
ap.add_argument("--out", required=True)
a = ap.parse_args()
idx = RealIndex()
net = make_net(a.arch).cuda().eval()
net.load_state_dict(torch.load(a.ckpt))
P, rows = {}, []
for iid in idx.split("test"):
    q, i = canonical_quad(idx.corners[iid])
    x = torch.from_numpy(warp_canvas(load(iid), q)).permute(2, 0, 1).float()[None] / 255.0
    o = fwd(net, (x - 0.5) / 0.25, idx.corners[iid], idx.K(iid), q)
    typ, side, occ, cl = decode_board({k: v[0] for k, v in o.items()}, canvas_perm(i), "lum")
    P[iid] = (typ, side)
    rows.append({"id": int(iid), "err_sq": 0.0, "err_px": 0.0})
os.makedirs(a.out, exist_ok=True)
pickle.dump({("gt", "lum"): P, ("det", "lum"): {}}, open(f"{a.out}/preds.pkl", "wb"))
json.dump(rows, open(f"{a.out}/board_rows.json", "w"))
print("evaluated", len(P), "test photos ->", a.out)
