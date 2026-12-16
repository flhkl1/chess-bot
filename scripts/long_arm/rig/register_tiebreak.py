#!/usr/bin/env python3
# Runs on the rig laptop (rig venv, PiecePose weights in the arm checkout). Called by board_selfcal.sh; reads saved frames, never moves the arm.
"""Which one-square shift of a wrist registration puts the PIECES on their squares? (2026-12-16, so a registration can be applied
with nobody checking overlays by eye: on 12-16 00:24 the winner had 315 lattice corners and a diagonal one-square slip 314, because a
checkerboard lattice fits equally well one square over, and colour cannot tell diagonal slips apart.)

For every look of a register/loop session (SESSION/loopcheck/check.json + its wrist frames), the PiecePose model finds the pieces
and their base keypoints. Each base pixel is cast as a ray onto the board plane under each hypothesis: the registered board, shifted
by df, dr in {-1, 0, 1} squares in its own frame. The mapped squares are scored against the session's FEN (empty square 1, wrong
colour 1, wrong type 0.5, off the board 1). The hypothesis with the lowest total wins. A shift wins only if it beats the unshifted
board by MARGIN or more.

  register_tiebreak.py SESSION [--hyp model|reg]   -> prints the table; exit 0 = the unshifted board wins clearly, 3 = a shift wins
  (its df dr are printed on the last line, "SHIFT df dr"), 4 = no clear winner (a person must look)"""
import argparse
import json
import os
import sys

os.environ.setdefault("OMP_NUM_THREADS", "2")
import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("session")
ap.add_argument("--hyp", choices=["reg", "model"], default="reg", help="reg: the registration's board (board_from_looks); model: the board model the looks ran with")
ap.add_argument("--weights", default=os.path.expanduser("~/Desktop/chess/chess-bot-long-arm/weights/piecepose-v2-set42/pose_v2_set42.pt"))
ap.add_argument("--margin", type=float, default=3.0)
ap.add_argument("--conf", type=float, default=0.35)
a = ap.parse_args()

d = json.load(open(os.path.join(a.session, "loopcheck/check.json")))
K = np.array(d["K"], float)
Kinv = np.linalg.inv(K)
s = float(d["square_m"])
T_RBm = np.array(d["T_RB"], float)
if a.hyp == "reg":
    if not d.get("board_from_looks"):
        sys.exit("no registration in check.json (board_from_looks): use --hyp model")
    T_base = np.array(d["board_from_looks"]["T_RB"], float)
else:
    T_base = T_RBm
occ = {}
for i, row in enumerate(d["fen"].split()[0].split("/")):  # rank 8 first
    f = 0
    for ch in row:
        if ch.isdigit():
            f += int(ch)
        else:
            occ[(f, 7 - i)] = ch
            f += 1


def shifted(T, df, dr):
    S_ = np.eye(4)
    S_[:3, 3] = [df * s, dr * s, 0.0]
    return T @ S_


hyps = {(df, dr): shifted(T_base, df, dr) for df in (-1, 0, 1) for dr in (-1, 0, 1)}

import torch  # noqa: E402

torch.set_num_threads(2)
from ultralytics import YOLO  # noqa: E402

model = YOLO(a.weights)
cost = {h: 0.0 for h in hyps}
n_det = 0
for r in d["rows"]:
    if not r.get("frame"):
        continue
    img = cv2.imread(os.path.join(a.session, "loopcheck", r["frame"]))
    if img is None:
        continue
    res = model.predict(img, imgsz=1280, conf=a.conf, iou=0.6, verbose=False, max_det=60)[0]
    if res.keypoints is None or len(res.boxes) == 0:
        continue
    kp = res.keypoints.xy.cpu().numpy()
    cls = res.boxes.cls.cpu().numpy().astype(int)
    dets = [(res.names[int(c)], k[0].astype(float)) for c, k in zip(cls, kp)]
    n_det += len(dets)
    T_Bm_cam = np.array(r["T_B_cam_fk"], float)
    for h, T in hyps.items():
        T_B_cam = np.linalg.inv(T) @ T_RBm @ T_Bm_cam
        R, o = T_B_cam[:3, :3], T_B_cam[:3, 3]
        for letter, (u, v) in dets:
            ray = R @ (Kinv @ np.array([u, v, 1.0]))
            if abs(ray[2]) < 1e-6:
                cost[h] += 1.0
                continue
            t = -o[2] / ray[2]
            x, y = (o + t * ray)[:2]
            f, rk = int(np.floor(x / s + 4)), int(np.floor(y / s + 4))
            if not (0 <= f < 8 and 0 <= rk < 8):
                cost[h] += 1.0
                continue
            e = occ.get((f, rk))
            if e is None or e.isupper() != letter.isupper():
                cost[h] += 1.0
            elif e.upper() != letter.upper():
                cost[h] += 0.5

ranked = sorted(cost.items(), key=lambda kv: kv[1])
print(f"{len(d['rows'])} looks, {n_det} piece detections; cost per hypothesis (board shifted df files, dr ranks; lower = the pieces sit on their FEN squares):")
for (df, dr), c in ranked:
    print(f"  df {df:+d} dr {dr:+d}: {c:6.1f}" + ("   <- the board as given" if (df, dr) == (0, 0) else ""))
best, c_best = ranked[0]
c0 = cost[(0, 0)]
second = ranked[1][1]
if best == (0, 0) and second - c0 >= a.margin:
    print(f"PIECES AGREE: the board as given wins by {second - c0:.1f} (margin {a.margin})")
    sys.exit(0)
if best != (0, 0) and c0 - c_best >= a.margin and second - c_best >= a.margin:
    print(f"PIECES SAY SHIFT: df {best[0]:+d} dr {best[1]:+d} beats the board as given by {c0 - c_best:.1f}")
    print(f"SHIFT {best[0]} {best[1]}")
    sys.exit(3)
print(f"NO CLEAR WINNER: best df {best[0]:+d} dr {best[1]:+d} {c_best:.1f}, as given {c0:.1f}, second {second:.1f} (margin {a.margin}): a person must look")
sys.exit(4)
