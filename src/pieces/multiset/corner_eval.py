# ruff: noqa: SIM115
"""Detector corner error and failure rate before/after self-training on photos with known corners: Fenit (dataset keypoints, gt_all.json) and ChessQ (the 30 photos with eyeball-verified
corners, chessq_corners_final_v2.json). Fully automatic detector = multi-scale BoardNet + lattice refinement (multiscale_detect.best). error = max corner error in squares (board plane of the true
corners, orientation-free); failure = no candidate or error > 0.5 square.   python corner_eval.py <board.pt> <tag>  -> results/pieces/multiset/corners_<tag>.json"""
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "real", "stress"), os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "board")]
from data import order_ccw_visual
from models import BoardNet
from multiscale_detect import best

OUT = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)


def err(c, gt):
    g = order_ccw_visual(np.asarray(gt, float)).astype(np.float32)
    H = cv2.getPerspectiveTransform(g, OUT)
    return min(np.linalg.norm(cv2.perspectiveTransform(np.roll(order_ccw_visual(np.asarray(c, float)), -k, axis=0).reshape(-1, 1, 2).astype(np.float32), H).reshape(-1, 2) - OUT, axis=1).max() for k in range(4))


net = BoardNet().cuda().eval()
net.load_state_dict(torch.load(sys.argv[1]))
res = {}
fen = json.load(open("data/pieces/stress/fenit/gt_all.json"))["gt"]
cq = json.load(open("results/pieces/real/stress/chessq_corners_final_v2.json"))["verified"]
sets = {"fenit": [(f"data/pieces/stress/fenit/img/{k}.jpg", v["corners"], v["elev"]) for k, v in sorted(fen.items())],
        "chessq30": [(f"data/pieces/stress/chessq/img/{k}.jpg", v["corners"], None) for k, v in sorted(cq.items())]}
for name, items in sets.items():
    e = []
    for path, gt, el in items:
        q, info = best(net, cv2.imread(path))
        e.append(99.0 if q is None else float(err(q, gt)))
    e = np.array(e)
    ok = e < 99
    res[name] = {"n": len(e), "no_candidate": int((~ok).sum()), "fail_rate": float((e > 0.5).mean()), "median_err_found": float(np.median(e[ok])) if ok.any() else None, "le0.1": float((e <= 0.1).mean()), "le0.25": float((e <= 0.25).mean()), "le0.5": float((e <= 0.5).mean())}
    if name == "fenit":
        el = np.array([x[2] for x in items])
        for lo, hi in ((0, 45), (45, 65), (65, 91)):
            m = (el >= lo) & (el < hi)
            res[name][f"fail_rate_{lo}-{hi}"] = float((e[m] > 0.5).mean())
    print(sys.argv[2], name, json.dumps(res[name]), flush=True)
os.makedirs("results/pieces/multiset", exist_ok=True)
json.dump(res, open(f"results/pieces/multiset/corners_{sys.argv[2]}.json", "w"), indent=1)
