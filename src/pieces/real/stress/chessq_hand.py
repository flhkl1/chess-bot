# ruff: noqa: SIM115
"""Apply hand-read board outlines: results/pieces/real/stress/chessq_hand_outer.json {id: [[x,y]x4]} = OUTER outline of the board object read off the
gridded views (original pixels, any starting corner, clockwise in the image), inset by `INSET` (default 0.06, per-id override via "<id>:f" keys in
chessq_hand_inset.json), then refine_robust -> chessq_corners_verified.json entries (source = hand + refinement)."""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]
from refine import inset_quad, refine_robust

R = "results/pieces/real/stress"
hand = json.load(open(f"{R}/chessq_hand_outer.json"))
inset = json.load(open(f"{R}/chessq_hand_inset.json")) if os.path.exists(f"{R}/chessq_hand_inset.json") else {}
out = json.load(open(f"{R}/chessq_hand_rough.json")) if os.path.exists(f"{R}/chessq_hand_rough.json") else {}
only = sys.argv[1:] or list(hand)
for i in only:
    im = cv2.imread(f"data/pieces/stress/chessq/img/{i}.jpg")
    f = inset.get(i, 0.06)
    rough = inset_quad(hand[i], f)
    q, info = refine_robust(im, rough)
    out[i] = {"outer": hand[i], "inset": f, "rough": rough.tolist(), "corners": q.tolist(), **{k: v for k, v in info.items()}}
    print(i, "accepted" if info.get("accepted") else "NOT accepted", info.get("inliers"), None if info.get("rms_sq") is None else round(info["rms_sq"], 3))
json.dump(out, open(f"{R}/chessq_hand_rough.json", "w"))
