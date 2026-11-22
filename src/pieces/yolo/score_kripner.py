# ruff: noqa: SIM115
"""Kripner robot overhead frames: king found / called K, and move reading, from the YOLO outputs, scored with the SAME functions as the ViT-S (src/pieces/overhead/eval_king.py evaluate/table).
Each frame's YOLO board -> (64,8) array [P(empty), 6 one-hot types, lum] with p_occ = 0.5+0.5*conf on decoded squares else 0, so the ViT-S evaluator applies unchanged. Variants:
  a ('cons')  = YOLO-detect on the fixed-camera consensus corners (the SAME corners as the ViT-S),   b ('frame') = YOLO-pose corners of each frame, oriented with the fixed-camera A1 hint.
  python score_kripner.py --tag s --thr 0.3      cwd = data checkout"""
import argparse
import json
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y
from score_sets import decode_with, pose_corners

ap = argparse.ArgumentParser()
ap.add_argument("--tag", required=True)
ap.add_argument("--thr", type=float, required=True)
a = ap.parse_args()
import eval_king as EK  # noqa: E402
from score import load_calib, oriented  # noqa: E402

preds = pickle.load(open(f"{Y.WORK}/preds/{a.tag}/kripner.pkl", "rb"))
items = Y.prepare_kripner()
_, hint = load_calib()
d, nopose = {}, 0
for it in items:
    p = preds[it["id"]]
    for src in ("cons", "frame"):
        if src == "cons":
            c = it["corners"]
        else:
            pc = pose_corners(p)
            if pc is None:
                nopose += 1
                continue
            c = oriented(pc, hint)
        dd = p["det"]
        m = dd["conf"] >= a.thr
        cam = Y.camera(c, p["W"], p["H"], None)
        pred, score = Y.decode(cam, (p["W"], p["H"]), dd["xyxy"][m], dd["cls"][m], dd["conf"][m])
        A = np.zeros((64, 8), np.float32)
        for s_ in range(64):
            if pred[s_] == 0:
                A[s_, 0] = 1.0
            else:
                A[s_, 0] = 1 - (0.5 + 0.5 * score[s_])
                A[s_, 1 + (pred[s_] - 1) % 6] = 1.0
                A[s_, 7] = 0.85 if pred[s_] <= 6 else 0.1
        d[f"{it['ep']}_{it['kind']}_{src}"] = A
eps_all = sorted(int(e) for e in EK.moves if int(e) not in (20, 94))
vit = np.load("results/pieces/overhead/probs_multiset.npz")
res = {"thr": a.thr, "frames_without_pose_box": nopose}
for name, dd_, srcs in (("yolo", d, ("cons", "frame")), ("vits", vit, ("cons", "frame"))):
    for src in srcs:
        res[f"{name}|{src}"] = EK.table(EK.evaluate(dd_, eps_all, src))


def king_called(dd_, src):
    names, types = "PNBRQK", {c: 0 for c in "PNBRQKE"}
    for ep in eps_all:
        mv = EK.moves[str(ep)]
        for kind, key in (("first", "source"), ("last", "target")):
            k = f"{ep}_{kind}_{src}"
            if k not in dd_:
                continue
            P = dd_[k]
            ks = EK.SQ.index(mv[key])
            if ks % 8 <= 5:
                types["E" if P[ks, 0] >= 0.5 else names[int(P[ks, 1:7].argmax())]] += 1
    return types


for name, dd_ in (("yolo", d), ("vits", vit)):
    for src in ("cons", "frame"):
        if name == "vits" and src == "frame":
            continue
        res[f"king_called|{name}|{src}"] = king_called(dd_, src)
        mid = [int(((1 - dd_[f"{ep}_{k}_{src}"][:, 0]) > 0.5).sum()) for ep in eps_all for k in ("m25", "m50", "m75") if f"{ep}_{k}_{src}" in dd_]
        res[f"mid_occupied_mean|{name}|{src}"] = {"mean": float(np.mean(mid)) if mid else None, "n": len(mid)}
json.dump(res, open(f"{Y.OUT}/kripner_{a.tag}.json", "w"), indent=1)
for k, v in res.items():
    if "|" in k and k.split("|")[0] in ("yolo", "vits"):
        print(k, "a-f:", v.get("a-f", {}).get("king_called_occupied"), "type K", v.get("a-f", {}).get("king_type_recall"), "| g-h:", v.get("g-h", {}).get("king_called_occupied"), "type K", v.get("g-h", {}).get("king_type_recall"), "| move(a)", v["move"]["a_known_source_exact"], "move(b)", v["move"]["b_no_prior_exact"])
    elif k.startswith(("king_called", "mid_")):
        print(k, v)
