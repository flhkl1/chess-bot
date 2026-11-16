# ruff: noqa: SIM115
"""Part 1, step 1: corners of the robot's overhead board from Kripner's SO-101 frames. Undistort with results/kripner_calib/overhead.json (fisheye-ish radial K/dist/newK), then the
fully automatic detector = multi-scale BoardNet (round 2, results/pieces/multiset/board_r2/board_last.pt) + lattice refinement (multiscale_detect.best), run on (a) each episode's
median image (arm removed) and (b) each episode's first and last frame. Raw detections (corner order arbitrary) are stored in undistorted pixel coordinates; orientation is applied by
orient.py (fixed-camera prior, not the automatic rule).   python corners.py --out data/kripner_real/corners_raw.json"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "real", "stress"), os.path.join(HERE, ".."), os.path.join(HERE, "..", "..")]
from models import BoardNet
from multiscale_detect import best

ap = argparse.ArgumentParser()
ap.add_argument("--board", default="results/pieces/multiset/board_r2/board_last.pt")
ap.add_argument("--out", required=True)
ap.add_argument("--frames", default="data/kripner_real/frames")
a = ap.parse_args()
cal = json.load(open("results/kripner_calib/overhead.json"))
K, D, newK, size = np.array(cal["K"]), np.array(cal["dist"]), np.array(cal["newK"]), tuple(cal["image_size"])
m1, m2 = cv2.initUndistortRectifyMap(K, D, None, newK, size, cv2.CV_32FC1)
net = BoardNet().cuda().eval()
net.load_state_dict(torch.load(a.board))
res = json.load(open(a.out)) if os.path.exists(a.out) else {}
files = sorted(glob.glob(f"{a.frames}/ep*_*.jpg"))
files = [f for f in files if any(f.endswith(s) for s in ("_median.jpg", "_first.jpg", "_last.jpg"))]
for n, f in enumerate(files):
    key = os.path.basename(f)[:-4]
    if key in res:
        continue
    im = cv2.remap(cv2.imread(f), m1, m2, cv2.INTER_LINEAR)
    q, info = best(net, im)
    res[key] = {"corners": None if q is None else np.asarray(q).tolist(), "inliers": info.get("inliers"), "rms_sq": info.get("rms_sq")}
    if n % 50 == 0:
        json.dump(res, open(a.out, "w"))
        print(n, len(files), flush=True)
json.dump(res, open(a.out, "w"))
print("done", len(res), "found", sum(v["corners"] is not None for v in res.values()))
