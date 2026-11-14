# ruff: noqa: SIM115
"""R1-equal: homography views at the SAME source photos and (approximately) the SAME camera trajectory as the R3 ViewCrafter clips.

  python src/pieces/real/r1_equal_views.py --arm lao_elev|lao_az|full --board <arm board.pt>
For every clip of src/views/bulk_manifest.json (group = arm, or all for 'full'), frames k = 3,6,...,24 of the clip's 25-frame trajectory
are mapped to a virtual camera: elevation = e0 + |d_theta| * k/24 (d_theta < 0 raises the camera), azimuth = az0 + d_phi * k/24 (positive = camera moves right =
azimuth increasing; sign convention assumed), same distance. Same 0.5-square corner filter as R3 (BoardNet precision floor on small frames).
Writes results/pieces/real/r1eq_<arm>_views.json = [[photo id, elev, az, dist, err], ...]."""

import argparse
import json
import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "board")]
from data_real import RealIndex, load
from geometry import OUTER, apply_h, h_from_corners
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet
from views import ANG, homography_view

T = {"elev_p20": (-20.0, 0.0), "elev_m15": (15.0, 0.0), "az_p45": (0.0, 45.0), "az_m45": (0.0, -45.0), "az_p90": (0.0, 90.0), "az_m90": (0.0, -90.0)}
ap = argparse.ArgumentParser()
ap.add_argument("--arm", required=True)
ap.add_argument("--board", required=True)
ap.add_argument("--tol", type=float, default=0.5)
a = ap.parse_args()
idx = RealIndex()
net = BoardNet().cuda().eval()
net.load_state_dict(torch.load(a.board))
out, n = [], 0
for m in json.load(open("src/views/bulk_manifest.json")):
    if a.arm != "full" and m["group"] != a.arm:
        continue
    iid, tgt = m["id"], m["targets"][0]
    e0, az0, d0 = ANG[iid]["elev"], ANG[iid]["az"], ANG[iid]["dist"] * 8
    dth, dph = (-float(np.clip(80.0 - e0, 0, 45)), 0.0) if tgt == "elev_to80" else T[tgt]
    img, c = load(iid), idx.corners[iid]
    for k in range(3, 25, 3):
        e, az = float(np.clip(e0 - dth * k / 24, 8, 88)), (az0 + dph * k / 24) % 360
        v, c4, grid, _ = homography_view(img, c, iid, e, az, d0)
        lb, A = letterbox(v)
        d = fit_board(board_probs(net, to_input(lb)[None])[0], A)
        n += 1
        if not d["ok"]:
            continue
        gt = np.array([grid[0, 0], grid[0, 8], grid[8, 8], grid[8, 0]])
        Hinv = np.linalg.inv(h_from_corners(gt))
        err = min(np.linalg.norm(apply_h(Hinv, np.roll(d["corners"], -j, axis=0)) - OUTER, axis=1).max() for j in range(4))
        if err <= a.tol:
            out.append([int(iid), e, az, float(d0), float(err)])
json.dump(out, open(f"results/pieces/real/r1eq_{a.arm}_views.json", "w"))
print(f"{a.arm}: {n} candidate views, kept {len(out)} ({100 * len(out) / n:.0f}%)")
