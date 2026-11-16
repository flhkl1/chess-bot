# ruff: noqa: SIM115
"""T4 follow-up: can lattice refinement (refine.py: sub-pixel X-corner fit on the 49 inner corners + RANSAC homography) repair corner error? ChessReD2K TEST photos, ground-truth
corners perturbed as in T4 (each corner moved by d squares in a random direction, d = 0.25 and 0.5, 3 seeds), then refine(iters=2). Reports the corner error (max over the 4 corners,
in squares) before/after, how often refinement was accepted by its own consistency check, and BASE accuracy (squares %, exact boards) with the perturbed vs the refined corners
(accepted ones replaced, rejected ones kept as they were)."""
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from data import canonical_quad, canvas_perm, warp_canvas
from data_real import RealIndex, load
from geometry import OUTER, apply_h, h_from_corners
from infer import decode_board, square_forward
from models import SquareNet
from refine import refine

idx = RealIndex()
test = idx.split("test")
sn = SquareNet().cuda().eval()
sn.load_state_dict(torch.load("results/pieces/real/base/squares/squares.pt"))


def err_sq(c, gt):
    """max corner error in squares, measured on the board plane of the true homography"""
    H = h_from_corners(gt)
    b = apply_h(np.linalg.inv(H), np.asarray(c))
    return float(np.linalg.norm(b - OUTER, axis=1).max())


def score(img, c, y):
    q, i = canonical_quad(c)
    x = torch.from_numpy(warp_canvas(img, q)).permute(2, 0, 1).float()[None] / 255.0
    o = square_forward(sn, (x - 0.5) / 0.25)
    typ, side, occ, cl = decode_board({k: v[0] for k, v in o.items()}, canvas_perm(i), "lum")
    return float((np.where(typ == 0, 0, typ + 6 * (side == 1)) == y).mean())


res = {}
for d in (0.25, 0.5):
    E0, E1, A0, A1, acc = [], [], [], [], []
    for seed in range(3):
        rng = np.random.default_rng(seed)
        for iid in test:
            gt = idx.corners[iid]
            img = load(iid)
            H = h_from_corners(gt)
            ang = rng.uniform(0, 2 * np.pi, 4)
            c0 = apply_h(H, OUTER + d * np.c_[np.cos(ang), np.sin(ang)])
            c1, info = refine(img, c0, iters=2)
            use = bool(info.get("accepted"))
            c1 = c1 if use else c0
            y = idx.labels[iid]
            E0.append(err_sq(c0, gt)); E1.append(err_sq(c1, gt)); acc.append(use)
            A0.append(score(img, c0, y)); A1.append(score(img, c1, y))
    E0, E1, A0, A1, acc = map(np.array, (E0, E1, A0, A1, acc))
    r = {"n": len(E0), "accepted": float(acc.mean()), "err_before_median": float(np.median(E0)), "err_after_median": float(np.median(E1)),
         "err_after_le0.1": float((E1 <= 0.1).mean()), "err_after_le0.25": float((E1 <= 0.25).mean()), "squares_before": 100 * float(A0.mean()), "squares_after": 100 * float(A1.mean()),
         "exact_before": 100 * float((A0 == 1).mean()), "exact_after": 100 * float((A1 == 1).mean()),
         "squares_after_accepted_only": 100 * float(A1[acc].mean()) if acc.any() else None, "wrong_when_accepted_err>0.25": float((E1[acc] > 0.25).mean()) if acc.any() else None}
    res[str(d)] = r
    print(f"d={d}: {json.dumps(r)}", flush=True)
json.dump(res, open("results/pieces/real/stress/t4b_refine.json", "w"), indent=1)
