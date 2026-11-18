# ruff: noqa: SIM115
"""Example predictions for the deck (T4): BASE SquareNet on 3 ChessReD2K test photos with corners jittered by d = 0, 0.25, 0.5 square (same recipe as t4_jitter.py, seed 0).
Writes results/pieces/real/stress/t4_examples.pkl = {(iid, d): (jittered corners, pred13)}; the photos are never copied."""
import os
import pickle
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from data import canonical_quad, canvas_perm, warp_canvas
from data_real import RealIndex, load
from geometry import OUTER, apply_h, h_from_corners
from infer import decode_board, square_forward
from models import SquareNet

idx = RealIndex()
test = idx.split("test")
ids = [test[10], test[100], test[200]]
sn = SquareNet().cuda().eval()
sn.load_state_dict(torch.load("results/pieces/real/base/squares/squares.pt"))
out = {}
for iid in ids:
    gt = idx.corners[iid]
    H = h_from_corners(gt)
    for d in (0.0, 0.25, 0.5):
        rng = np.random.default_rng(0)
        ang = rng.uniform(0, 2 * np.pi, 4)
        c = apply_h(H, OUTER + d * np.c_[np.cos(ang), np.sin(ang)])
        q, i = canonical_quad(c)
        x = torch.from_numpy(warp_canvas(load(iid), q)).permute(2, 0, 1).float()[None] / 255.0
        o = square_forward(sn, (x - 0.5) / 0.25)
        typ, side, occ, cl = decode_board({k: v[0] for k, v in o.items()}, canvas_perm(i), "lum")
        out[(iid, d)] = (c, np.where(typ == 0, 0, typ + 6 * (side == 1)), idx.labels[iid])
pickle.dump(out, open("results/pieces/real/stress/t4_examples.pkl", "wb"))
print("ok", ids)
