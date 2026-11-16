# ruff: noqa: SIM115
"""T4: corner jitter. BASE SquareNet on the ChessReD2K TEST photos with the ground-truth corners perturbed by d = 0, 0.1, 0.25, 0.5 square (each corner moved by a
vector of length d squares in a random direction ON THE BOARD PLANE, mapped back through the true homography), 5 seeds. Orientation = the true one (the cyclic corner
order is kept). Output results/pieces/real/stress/t4_jitter.json + printed table (squares %, exact boards %, mean over seeds, 95% CI over photos x seeds)."""
import json
import os
import sys

import cv2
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
sn = SquareNet().cuda().eval()
sn.load_state_dict(torch.load("results/pieces/real/base/squares/squares.pt"))
res = {}
for d in (0.0, 0.1, 0.25, 0.5):
    accs, exact = [], []
    for seed in range(5 if d > 0 else 1):
        rng = np.random.default_rng(seed)
        for iid in test:
            c = idx.corners[iid]
            H = h_from_corners(c)
            ang = rng.uniform(0, 2 * np.pi, 4)
            bq = OUTER + d * np.c_[np.cos(ang), np.sin(ang)]
            cq = apply_h(H, bq)
            q, i = canonical_quad(cq)
            canvas = warp_canvas(load(iid), q)
            x = torch.from_numpy(canvas).permute(2, 0, 1).float()[None] / 255.0
            o = square_forward(sn, (x - 0.5) / 0.25)
            typ, side, occ, cl = decode_board({k: v[0] for k, v in o.items()}, canvas_perm(i), "lum")
            p = np.where(typ == 0, 0, typ + 6 * (side == 1))
            ok = p == idx.labels[iid]
            accs.append(ok.mean())
            exact.append(ok.all())
    a, e = np.array(accs), np.array(exact, float)
    B = [np.random.default_rng(1).integers(0, len(a), len(a)) for _ in range(1)]
    rng = np.random.default_rng(2)
    bs = [rng.integers(0, len(a), len(a)) for _ in range(500)]
    res[str(d)] = {"n": len(a), "squares": 100 * float(a.mean()), "squares_ci": [100 * float(np.percentile([a[b].mean() for b in bs], 2.5)), 100 * float(np.percentile([a[b].mean() for b in bs], 97.5))],
                   "exact": 100 * float(e.mean()), "exact_ci": [100 * float(np.percentile([e[b].mean() for b in bs], 2.5)), 100 * float(np.percentile([e[b].mean() for b in bs], 97.5))]}
    print(f"jitter {d}: n={len(a)} squares {res[str(d)]['squares']:.2f}% (CI {res[str(d)]['squares_ci'][0]:.2f}-{res[str(d)]['squares_ci'][1]:.2f}) exact boards {res[str(d)]['exact']:.1f}% (CI {res[str(d)]['exact_ci'][0]:.1f}-{res[str(d)]['exact_ci'][1]:.1f})", flush=True)
json.dump(res, open("results/pieces/real/stress/t4_jitter.json", "w"), indent=1)
