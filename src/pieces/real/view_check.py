# ruff: noqa: SIM115
"""Step 2 (main venv): check generated views against their projected labels with the real-trained BoardNet, make contact sheets.

  python src/pieces/real/view_check.py --board results/pieces/real/base/board/board.pt
Agreement per view = max corner error (in squares, plane of the projected grid, best of the 4 rotations) between the corners
BoardNet detects in the generated view and the corners projected through the requested camera. A view is accepted if <= 0.25 square.
Sheets show the projected grid and the FEN letters (green = White, cyan = Black) for eyeballing changed / dropped / duplicated pieces."""

import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), HERE]
from data_real import RealIndex
from geometry import OUTER, apply_h, h_from_corners
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet
from view_sheet import overlay

ap = argparse.ArgumentParser()
ap.add_argument("--board", required=True)
ap.add_argument("--tol", type=float, default=0.25)
a = ap.parse_args()
V = "data/pieces/real/views"
meta = json.load(open(f"{V}/meta.json"))
idx = RealIndex()
net = BoardNet().cuda().eval()
net.load_state_dict(torch.load(a.board))
for m in meta:
    im = cv2.imread(f"{V}/{m['iid']}_{m['view']}_{m['method']}.jpg")
    grid = np.array(m["grid"])
    gt = np.array([grid[0, 0], grid[0, 8], grid[8, 8], grid[8, 0]])
    lb, A = letterbox(im)
    d = fit_board(board_probs(net, to_input(lb)[None])[0], A)
    m["err_sq"] = float("inf")
    if d["ok"]:
        best = 1e9
        for k in range(4):
            p = np.roll(d["corners"], -k, axis=0)
            e = np.linalg.norm(apply_h(np.linalg.inv(h_from_corners(gt)), p) - OUTER, axis=1).max()
            best = min(best, e)
        m["err_sq"] = float(best)
    m["accepted"] = bool(m["err_sq"] <= a.tol)
res = {}
for method in ("homography", "depth"):
    for view in sorted({m["view"] for m in meta}) + ["ALL"]:
        s = [m for m in meta if m["method"] == method and (view == "ALL" or m["view"] == view)]
        e = np.array([x["err_sq"] for x in s])
        res[f"{method}|{view}"] = {"n": len(s), "accepted": float(np.mean([x["accepted"] for x in s])), "median_err_sq": float(np.median(e[np.isfinite(e)])) if np.isfinite(e).any() else None,
                                   "mean_hole": float(np.mean([x["hole"] for x in s])) if method == "depth" else None}
json.dump({"summary": res, "views": meta}, open("results/pieces/real/views/view_check.json", "w"), indent=1)
print("| method | view | n | accepted (<=%.2f sq) | median corner err (sq) | mean hole fraction |\n|---|---|---|---|---|---|" % a.tol)
for k, r in res.items():
    me, mh = r["median_err_sq"], r["mean_hole"]
    print(f"| {k.split('|')[0]} | {k.split('|')[1]} | {r['n']} | {100 * r['accepted']:.0f}% | {me if me is None else round(me, 3)} | {'-' if mh is None else round(mh, 2)} |")
# sheets
VN = ["elev+20", "elev80", "elev-15", "az+45", "az-45", "az+90", "az-90"]
for method in ("homography", "depth"):
    rows = []
    for iid in sorted({m["iid"] for m in meta}):
        tiles = []
        for vn in VN:
            m = next(x for x in meta if x["iid"] == iid and x["view"] == vn and x["method"] == method)
            im = cv2.imread(f"{V}/{iid}_{vn}_{method}.jpg")
            t = overlay(im, np.array(m["grid"]), idx.labels[iid], f"{iid} {vn} err {m['err_sq']:.2f}{' REJ' if not m['accepted'] else ''}")
            tiles.append(cv2.resize(t, (400, 400)))
        rows.append(np.hstack(tiles))
    for k in range(0, len(rows), 5):
        cv2.imwrite(f"results/pieces/real/views/sheet_{method}_{k // 5}.jpg", np.vstack(rows[k : k + 5]), [cv2.IMWRITE_JPEG_QUALITY, 85])
print("sheets written")
