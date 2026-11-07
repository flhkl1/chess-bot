"""Image -> robot table-plane calibration, and board squares in robot coordinates.

Why this is enough: the board lies on the table, so image->table is a homography. Composing it with
the detector's board->image homography gives board->robot directly. No intrinsics or hand-eye solve is
needed for the overhead camera (undistort first if the lens is wide; see calib_charuco.py).

Procedure (Jack, ~10 min):
  1. Put 6-9 small markers (tape crosses) spread over the reachable table area, including outside
     where the board will go.
  2. For each one: jog the gripper tip onto it and record the robot's FK (x, y) in mm (base frame);
     then click / detect its pixel in an overhead image taken with the arm out of view.
  3. Save to a CSV with columns u,v,x_mm,y_mm and run:
       python table_calib.py fit calib_points.csv --out results/calib/img_to_robot.json
     It reports leave-one-out error in mm, which is the honest accuracy number for the proposal.
"""

import argparse
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "board"))
from geometry import SQUARE_NAMES, apply_h


def fit_img_to_robot(uv, xy, ransac_mm=None):
    uv = np.asarray(uv, np.float64)
    xy = np.asarray(xy, np.float64)
    if ransac_mm:
        H, mask = cv2.findHomography(uv, xy, cv2.RANSAC, ransac_mm)
    else:
        H, mask = cv2.findHomography(uv, xy, 0)
    return H


def loo_error(uv, xy):
    """Leave-one-out error (mm): fit on n-1 points, predict the held-out one."""
    uv = np.asarray(uv, np.float64)
    xy = np.asarray(xy, np.float64)
    errs = []
    for i in range(len(uv)):
        m = np.arange(len(uv)) != i
        H = fit_img_to_robot(uv[m], xy[m])
        errs.append(np.linalg.norm(apply_h(H, uv[i : i + 1])[0] - xy[i]))
    return np.array(errs)


def board_to_robot(H_board_img, H_img_robot):
    return H_img_robot @ H_board_img


def square_centers_robot(H_board_robot):
    """{name: (x_mm, y_mm)} for all 64 squares, plus board yaw (deg) and square size (mm)."""
    centers = np.array([[f + 0.5, r + 0.5] for r in range(8) for f in range(8)])
    xy = apply_h(H_board_robot, centers)
    a1, h1, a8 = apply_h(H_board_robot, [[0, 0], [8, 0], [0, 8]])
    yaw = np.degrees(np.arctan2(*(h1 - a1)[::-1]))
    sq = 0.5 * (np.linalg.norm(h1 - a1) + np.linalg.norm(a8 - a1)) / 8
    return {n: tuple(p) for n, p in zip(SQUARE_NAMES, xy, strict=True)}, float(yaw), float(sq)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit")
    f.add_argument("csv")
    f.add_argument("--out", default="img_to_robot.json")
    a = ap.parse_args()
    if a.cmd == "fit":
        d = np.genfromtxt(a.csv, delimiter=",", names=True)
        uv = np.stack([d["u"], d["v"]], 1)
        xy = np.stack([d["x_mm"], d["y_mm"]], 1)
        H = fit_img_to_robot(uv, xy)
        e = loo_error(uv, xy)
        print(f"{len(uv)} points. Leave-one-out error mm: median {np.median(e):.2f}, max {e.max():.2f}")
        for i, ei in enumerate(e):
            print(
                f"  point {i}: {ei:.2f} mm" + ("   <-- check this one" if ei > 3 * np.median(e) + 1 else "")
            )
        os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
        Path(a.out).write_text(json.dumps({"H_img_robot": H.tolist(), "loo_mm": e.tolist()}, indent=1))
        print("saved", a.out)


if __name__ == "__main__":
    main()
