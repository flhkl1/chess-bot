# ruff: noqa: SIM115
"""Corner QA for the overhead frames: (1) agreement of each frame's own detection with the episode median detection (max corner distance in squares on the board plane of the median
grid, orientation-free); (2) contact sheets (undistorted board crop x3 with the 8x8 grid and a red a1 marker + 'a1'), the episodes chosen at random with a fixed seed.
  python corner_qa.py [n_sheets_episodes=60]"""
import json
import os
import random
import sys

import cv2
import numpy as np

sys.path[:0] = ["src/pieces/overhead", "src/pieces", "src/board"]
from score import load_calib, oriented

OUT = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)
raw = json.load(open("data/kripner_real/corners_raw.json"))
(m1, m2), hint = load_calib()
eps = sorted({int(k[2:5]) for k in raw})


def err_vs(c, ref):
    H = cv2.getPerspectiveTransform(np.asarray(ref, np.float32), OUT)
    return min(np.linalg.norm(cv2.perspectiveTransform(np.roll(np.asarray(c, np.float32), -k, axis=0).reshape(-1, 1, 2), H).reshape(-1, 2) - OUT, axis=1).max() for k in range(4))


from data import order_ccw_visual  # noqa: E402

rows = {}
for ep in eps:
    med = order_ccw_visual(np.asarray(raw[f"ep{ep:03d}_median"]["corners"], float))
    for kind in ("first", "last"):
        c = order_ccw_visual(np.asarray(raw[f"ep{ep:03d}_{kind}"]["corners"], float))
        rows[f"{ep}_{kind}"] = float(err_vs(c, med))
e = np.array(list(rows.values()))
print(f"frame-vs-median corner agreement over {len(e)} frames: <=0.1 sq {np.mean(e <= .1):.3f}, <=0.25 {np.mean(e <= .25):.3f}, <=0.5 {np.mean(e <= .5):.3f}, median {np.median(e):.3f}, max {e.max():.2f}")
json.dump(rows, open("results/pieces/overhead/frame_vs_median.json", "w")) if os.path.isdir("results/pieces/overhead") else None
# median-corner spread across episodes (fixed camera: a1 position should barely move)
a1 = np.array([oriented(raw[f"ep{ep:03d}_median"]["corners"], hint)[0] for ep in eps])
print("a1 pixel position over episodes: median", np.median(a1, 0).round(1), "std", a1.std(0).round(2), "max dev", np.abs(a1 - np.median(a1, 0)).max().round(1))
n = int(sys.argv[1]) if len(sys.argv) > 1 else 60
pick = sorted(random.Random(0).sample(eps, n))
tiles = []
for ep in pick:
    im = cv2.remap(cv2.imread(f"data/kripner_real/frames/ep{ep:03d}_median.jpg"), m1, m2, cv2.INTER_LINEAR)
    co = oriented(raw[f"ep{ep:03d}_median"]["corners"], hint)
    H = cv2.getPerspectiveTransform(OUT, co.astype(np.float32))
    x0, y0 = (co.min(0) - 40).astype(int)
    x1, y1 = (co.max(0) + 40).astype(int)
    for k in range(9):
        for a, b in (([k, 0], [k, 8]), ([0, k], [8, k])):
            p = cv2.perspectiveTransform(np.array([[a], [b]], np.float32), H).reshape(2, 2)
            cv2.line(im, tuple(np.round(p[0]).astype(int)), tuple(np.round(p[1]).astype(int)), (0, 255, 0), 1, cv2.LINE_AA)
    cv2.circle(im, tuple(np.round(co[0]).astype(int)), 4, (0, 0, 255), -1)
    cv2.putText(im, "a1", tuple((np.round(co[0]) + [5, -5]).astype(int)), 0, 0.5, (0, 0, 255), 2)
    t = cv2.resize(im[max(y0, 0) : y1, max(x0, 0) : x1], None, fx=2.2, fy=2.2, interpolation=cv2.INTER_CUBIC)
    t = cv2.resize(t, (430, 430))
    cv2.putText(t, f"ep{ep}", (6, 24), 0, 0.8, (255, 255, 255), 3)
    cv2.putText(t, f"ep{ep}", (6, 24), 0, 0.8, (0, 0, 0), 1)
    tiles.append(t)
os.makedirs("data/kripner_real/qa", exist_ok=True)
for s in range(0, len(tiles), 20):
    chunk = tiles[s : s + 20]
    while len(chunk) % 5:
        chunk.append(np.zeros_like(chunk[0]))
    cv2.imwrite(f"data/kripner_real/qa/median_grid_{s // 20}.jpg", np.vstack([np.hstack(chunk[i : i + 5]) for i in range(0, len(chunk), 5)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
print(len(pick), "episodes in", (len(tiles) + 19) // 20, "sheets")
