# ruff: noqa: SIM115
"""T1 corner sets. auto = chessq_auto.json (multi-scale BoardNet + lattice refinement, no human input). verified = photos whose corners I checked by eye on
overlay sheets: auto corners if the overlay was right, otherwise hand-read quads (chessq_hand_quads.json, original pixels, read off gridded views)
polished by one refine() step if it moves them <= 0.25 square. Photos whose corners could not be made right are NOT in `verified` (listed in `excluded`).
  reads results/pieces/real/stress/chessq_verified_ids.json = {"auto_ok": [ids], "hand": [ids], "excluded": [ids]} written after the overlay review."""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]
from refine import refine

R = "results/pieces/real/stress"
auto = json.load(open(f"{R}/chessq_auto.json"))
hand = json.load(open(f"{R}/chessq_hand_quads.json"))
ver = json.load(open(f"{R}/chessq_verified_ids.json"))
out = {}
for i in ver["auto_ok"]:
    out[i] = {"corners": auto[i]["corners"], "source": "auto"}
for i in ver["hand"]:
    im = cv2.imread(f"data/pieces/stress/chessq/img/{i}.jpg")
    q = np.array(hand[i], float)
    r, info = refine(im, q, iters=1)
    sq = np.sqrt(cv2.contourArea(q.astype(np.float32))) / 8
    use = info.get("accepted") and np.abs(r - q).max() <= 0.25 * sq
    out[i] = {"corners": (r if use else q).tolist(), "source": "hand+refine" if use else "hand", "hand": q.tolist()}
json.dump({"verified": out, "excluded": ver["excluded"]}, open(f"{R}/chessq_corners_final.json", "w"))
print(len(out), "verified corners;", len(ver["excluded"]), "excluded")
