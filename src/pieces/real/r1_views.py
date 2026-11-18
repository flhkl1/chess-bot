# ruff: noqa: SIM115
"""R1: homography views of TRAIN photos steered toward the held-out angles, filtered by the 0.25-square corner check.

  python src/pieces/real/r1_views.py --arm lao_elev|lao_az|full --board results/pieces/real/<arm board>/board.pt
Candidates per train photo (4, deterministic seeds):
  lao_elev : source photos with elevation < 45 (the LAO-elev training photos); virtual camera elevation U(50, 78), azimuth change +-U(0, 25)
  lao_az   : source photos in the White half; virtual azimuth U(100, 260) (Black half), elevation = source +-5
  full     : all train photos; elevation U(25, 75), azimuth change +-U(0, 40)
A candidate is kept if the arm's BoardNet (trained WITHOUT the held-out angles for the LAO arms) detects the board in the warped
view within 0.25 square of the projected corners (max corner error over the 4 corners, best of 4 rotations); at most 2 are kept per photo.
Writes results/pieces/real/r1_<arm>_views.json = [[photo id, elev, az, dist, err_sq], ...] (parameters only; no image is stored)."""

import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..")]
from data_real import RealIndex, load
from geometry import OUTER, apply_h, h_from_corners
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet
from views import ANG, homography_view

ap = argparse.ArgumentParser()
ap.add_argument("--arm", required=True, choices=["lao_elev", "lao_az", "full"])
ap.add_argument("--board", required=True)
ap.add_argument("--cands", type=int, default=4)
ap.add_argument("--keep", type=int, default=2)
ap.add_argument("--tol", type=float, default=0.25)
a = ap.parse_args()
idx = RealIndex()
ids = idx.split("train", 45 if a.arm == "lao_elev" else None, a.arm == "lao_az")
net = BoardNet().cuda().eval()
net.load_state_dict(torch.load(a.board))
rng = np.random.default_rng({"lao_elev": 1, "lao_az": 2, "full": 3}[a.arm])
out, n_cand, n_ok = [], 0, 0
for iid in ids:
    img, c = load(iid), idx.corners[iid]
    e0, az0, d0 = ANG[iid]["elev"], ANG[iid]["az"], ANG[iid]["dist"] * 8
    kept = []
    for _ in range(a.cands):
        if a.arm == "lao_elev":
            e, az = rng.uniform(50, 78), (az0 + rng.choice([-1, 1]) * rng.uniform(0, 25)) % 360
        elif a.arm == "lao_az":
            e, az = float(np.clip(e0 + rng.uniform(-5, 5), 10, 85)), rng.uniform(100, 260)
        else:
            e, az = rng.uniform(25, 75), (az0 + rng.choice([-1, 1]) * rng.uniform(0, 40)) % 360
        v, c4, grid, _ = homography_view(img, c, iid, e, az, d0)
        lb, A = letterbox(v)
        d = fit_board(board_probs(net, to_input(lb)[None])[0], A)
        n_cand += 1
        if not d["ok"]:
            continue
        gt = np.array([grid[0, 0], grid[0, 8], grid[8, 8], grid[8, 0]])
        Hinv = np.linalg.inv(h_from_corners(gt))
        err = min(np.linalg.norm(apply_h(Hinv, np.roll(d["corners"], -k, axis=0)) - OUTER, axis=1).max() for k in range(4))
        if err <= a.tol and len(kept) < a.keep:
            kept.append([int(iid), float(e), float(az), float(d0), float(err)])
            n_ok += 1
    out += kept
os.makedirs("results/pieces/real", exist_ok=True)
json.dump(out, open(f"results/pieces/real/r1_{a.arm}_views.json", "w"))
print(f"{a.arm}: {len(ids)} source photos, {n_cand} candidates, accepted (<= {a.tol} sq) {n_ok}, kept {len(out)} views ({len(out) / len(ids):.2f} per photo)")
