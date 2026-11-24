"""Fit per-elevation-bin temperatures on the FIT half of the human-45 and report the HELD-OUT half before/after (uses calibrate.py).
  python fit_elevation_calibration.py EVAL13_BASE ITEMS_H45_SPLIT.json CALIB_JSON OUT_PARAMS.json OUT_REPORT.json"""
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "real", "stress"))
import calibrate as C
from pose import focal_elev

base, items_path, calib, out_params, out_report = sys.argv[1:6]
Z = np.load(base + ".npz")["logits"]
M = json.load(open(base + ".meta.json"))
items = {x["id"]: x for x in json.load(open(items_path))}
c = json.load(open(calib))["T_plus_class_bias"]
T0, b0 = c["T"], np.array(c["bias"])
boards = []
for i, m in enumerate(M):
    it = items[m["id"]]
    h, w = cv2.imread(it["path"]).shape[:2]
    boards.append({"el": float(focal_elev(np.array(it["corners"]), w, h)[1]), "L": Z[i], "y": np.array(it["y"]), "src": it["src"]})
fit = [b for b in boards if b["src"] == "h45_fit"]
held = [b for b in boards if b["src"].startswith("h45_held")]
params = C.fit_elevation_temperatures(fit, T0, b0)
json.dump(params, open(out_params, "w"), indent=1)


def stats(group, view_aware):
    P, y, trusted = [], [], []
    for b in group:
        v = b["y"] >= 0
        p, info = C.apply_view_aware(b["L"], b["el"], params, T0, b0) if view_aware else (C.apply(b["L"], T0, b0), {"trusted": True})
        P.append(p[v]); y.append(b["y"][v]); trusted += [info["trusted"]] * int(v.sum())
    P, y = np.concatenate(P), np.concatenate(y)
    top, pr = P.max(-1), P.argmax(-1)
    e, _ = C.ece(top, pr == y)
    return {"boards": len(group), "squares": int(len(y)), "err_rate": float((pr != y).mean()), "ece": float(e), "mean_conf": float(top.mean()), "squares_p>=0.9": int((top >= 0.9).sum()),
            "wrong_p>=0.9": int(((pr != y) & (top >= 0.9)).sum()), "wrong_p>=0.97": int(((pr != y) & (top >= 0.97)).sum()), "untrusted_squares": int((~np.array(trusted)).sum())}


rep = {"params": params, "held_out": {}}
for k in list(range(len(C.ELEV_BINS))) + ["all"]:
    g = held if k == "all" else [b for b in held if C.elevation_bin(b["el"]) == k]
    if g:
        name = "all" if k == "all" else f"{C.ELEV_BINS[k][0]}-{C.ELEV_BINS[k][1]}"
        rep["held_out"][name] = {"global_T": stats(g, False), "view_aware": stats(g, True)}
json.dump(rep, open(out_report, "w"), indent=1)
print("extra temperature tau per bin", params["tau"], "fit boards", params["fit_boards"])
for n, v in rep["held_out"].items():
    a, b = v["global_T"], v["view_aware"]
    print(f"{n:6s} boards {a['boards']:2d} squares {a['squares']:4d} err {a['err_rate']:.3f} | ECE {a['ece']:.3f} -> {b['ece']:.3f} | wrong p>=0.97 {a['wrong_p>=0.97']:3d} -> {b['wrong_p>=0.97']:3d} | wrong p>=0.9 {a['wrong_p>=0.9']:3d} -> {b['wrong_p>=0.9']:3d} | squares p>=0.9 {a['squares_p>=0.9']:4d} -> {b['squares_p>=0.9']:4d} | untrusted squares {b['untrusted_squares']}")
