# ruff: noqa: SIM115
"""R3: ViewCrafter frames of TRAIN photos (pulled from Drive: data/pieces/real/views/viewcrafter_bulk/p<id>/<target>/frame_XX.png +
labels.json) filtered by the same 0.25-square corner check as R1 and subsampled (every 3rd frame from 3 to 24: 3,6,...,24).

  python src/pieces/real/r3_views.py --arm lao_elev|lao_az|full --board results/pieces/real/<arm board>/board.pt
Arm sources (equal-source with R1): lao_elev = clips of the 'lao_elev' group; lao_az = group 'lao_az'; full = all 240 clips.
Writes results/pieces/real/r3_<arm>_views.json = [[photo id, clip dir, frame, err_sq], ...] and prints counts per view type."""

import argparse
import json
import os
import sys
from collections import Counter

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "board")]
from geometry import OUTER, apply_h, h_from_corners
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet

ap = argparse.ArgumentParser()
ap.add_argument("--arm", required=True, choices=["lao_elev", "lao_az", "full"])
ap.add_argument("--board", required=True)
ap.add_argument("--root", default="data/pieces/real/views/viewcrafter_bulk")
ap.add_argument("--tol", type=float, default=0.5)
a = ap.parse_args()
man = json.load(open("src/views/bulk_manifest.json"))
net = BoardNet().cuda().eval()
net.load_state_dict(torch.load(a.board))
out, n_all, ok_by = [], 0, Counter()
tot_by = Counter()
for m in man:
    if a.arm != "full" and m["group"] != a.arm:
        continue
    iid, tgt = m["id"], m["targets"][0]
    tgt = tgt if isinstance(tgt, str) else tgt["name"]
    clip = f"{a.root}/p{iid}/{tgt}"
    if not os.path.exists(f"{clip}/labels.json"):
        continue
    L = json.load(open(f"{clip}/labels.json"))
    for k in range(3, 25, 3):
        im = cv2.imread(f"{clip}/frame_{k:02d}.png")
        grid = np.array(L["frames"][k]["grid"], float)
        gt = np.array([grid[0, 0], grid[0, 8], grid[8, 8], grid[8, 0]])
        lb, A = letterbox(im)
        d = fit_board(board_probs(net, to_input(lb)[None])[0], A)
        n_all += 1
        tot_by[tgt] += 1
        if not d["ok"]:
            continue
        Hinv = np.linalg.inv(h_from_corners(gt))
        err = min(np.linalg.norm(apply_h(Hinv, np.roll(d["corners"], -j, axis=0)) - OUTER, axis=1).max() for j in range(4))
        if err <= a.tol:
            out.append([int(iid), clip, k, float(err)])
            ok_by[tgt] += 1
json.dump(out, open(f"results/pieces/real/r3_{a.arm}_views.json", "w"))
print(f"{a.arm}: {n_all} candidate frames, kept {len(out)} ({100 * len(out) / max(n_all, 1):.0f}%); per target kept/candidates:", {t: f"{ok_by[t]}/{tot_by[t]}" for t in tot_by})
