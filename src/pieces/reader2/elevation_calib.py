"""Do the qkb_mixup / other_type errors concentrate on near-overhead views, and does view-aware calibration help?
Elevation of the camera above the board centre from the 4 corners (pose.focal_elev). Temperature per elevation bin fitted on the FIT half only,
evaluated on the held-out half. Also reports the bin split on the unseen Fenit/ChessQ boards for context.
  python elevation_calib.py EVAL13_BASE ITEMS_H45_SPLIT.json CALIB_JSON OUT.json"""
import json
import os
import sys

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "real", "stress"))
import calibrate as C
from pose import focal_elev

base, items_path, calib, outp = sys.argv[1:5]
BINS = [(0, 45), (45, 60), (60, 75), (75, 91)]
Z = np.load(base + ".npz")["logits"]
M = json.load(open(base + ".meta.json"))
items = {x["id"]: x for x in json.load(open(items_path))}
c = json.load(open(calib))["T_plus_class_bias"]
T0, b0 = c["T"], np.array(c["bias"])
rows = []
for i, m in enumerate(M):
    it = items[m["id"]]
    im = cv2.imread(it["path"])
    h, w = im.shape[:2]
    el = float(focal_elev(np.array(it["corners"]), w, h)[1])
    rows.append({"el": el, "bin": next(k for k, (lo, hi) in enumerate(BINS) if lo <= el < hi), "y": np.array(it["y"]), "L": Z[i], "src": it["src"]})


def sel(rs, fn=lambda r: True):
    return [r for r in rs if fn(r)]


def stack(rs):
    L = np.concatenate([r["L"][r["y"] >= 0] for r in rs]) if rs else np.zeros((0, 13))
    y = np.concatenate([r["y"][r["y"] >= 0] for r in rs]) if rs else np.zeros(0, int)
    return L, y


def ece_of(P, y):
    top, pr = P.max(-1), P.argmax(-1)
    e, _ = C.ece(top, pr == y)
    return e


def fit_T(L, y):
    Lt, yt = torch.tensor(L / 1.0, dtype=torch.float64), torch.tensor(y)
    lt = torch.zeros(1, dtype=torch.float64, requires_grad=True)
    opt = torch.optim.LBFGS([lt], lr=0.5, max_iter=100)

    def cl():
        opt.zero_grad()
        l = torch.nn.functional.cross_entropy((Lt + torch.tensor(b0 * T0)) / (T0 * lt.exp()), yt)
        l.backward()
        return l
    opt.step(cl)
    return float(T0 * lt.exp())


fit_rows = sel(rows, lambda r: r["src"] == "h45_fit")
held_rows = sel(rows, lambda r: r["src"].startswith("h45_held"))
res = {"bins_deg": BINS, "n_boards": {"fit": len(fit_rows), "held": len(held_rows)}}
res["elevation_of_held_boards"] = sorted(round(r["el"]) for r in held_rows)
# error modes by bin on held-out half and (context) Fenit/ChessQ
NAMES = C and ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
def mode_counts(rs):
    out = {k: [0, 0, 0] for k in range(len(BINS))}  # errors, qkb errors, other_type errors; plus squares via second dict
    sq = {k: [0, 0] for k in range(len(BINS))}  # occupied squares, qkb-true squares
    for r in rs:
        P = (C.apply(r["L"], T0, b0)).argmax(-1)
        y = r["y"]
        v = y >= 0
        ty, tp = np.where(y <= 6, y, y - 6), np.where(P <= 6, P, P - 6)
        occ = v & (y > 0)
        qkb_true = occ & np.isin(ty, (3, 5, 6))
        wrong = v & (P != y)
        qkb_err = wrong & occ & (P > 0) & np.isin(ty, (3, 5, 6)) & np.isin(tp, (3, 5, 6)) & (ty != tp)
        other = wrong & occ & (P > 0) & (ty != tp) & ~qkb_err & ~((ty == 1) & (tp == 3))
        k = r["bin"]
        out[k][0] += int(wrong.sum()); out[k][1] += int(qkb_err.sum()); out[k][2] += int(other.sum())
        sq[k][0] += int(occ.sum()); sq[k][1] += int(qkb_true.sum())
    return out, sq
for name, rs in (("held_out_human45", held_rows), ("fit_human45", fit_rows), ("fenit_chessq_context", sel(rows, lambda r: r["src"] in ("fenit", "chessq")))):
    if not rs:
        continue
    out, sq = mode_counts(rs)
    res["modes_by_bin_" + name] = {f"{BINS[k][0]}-{BINS[k][1]}": {"boards": sum(1 for r in rs if r["bin"] == k), "wrong_squares": out[k][0], "occupied": sq[k][0], "qkb_errors": out[k][1], "true_qkb_squares": sq[k][1], "qkb_err_rate": out[k][1] / max(sq[k][1], 1), "other_type_errors": out[k][2], "other_type_rate_per_occupied": out[k][2] / max(sq[k][0], 1)} for k in range(len(BINS))}
# view-aware calibration fitted on the fit half only: one temperature per bin that has >= 2 fit boards, else the global
Tbin = {}
for k in range(len(BINS)):
    rs = sel(fit_rows, lambda r: r["bin"] == k)
    L, y = stack(rs)
    Tbin[k] = fit_T(L, y) if len(rs) >= 2 and len(y) >= 150 else T0
res["T_global"] = T0
res["T_per_bin_fit_half"] = {f"{BINS[k][0]}-{BINS[k][1]}": Tbin[k] for k in range(len(BINS))}
res["fit_boards_per_bin"] = {f"{BINS[k][0]}-{BINS[k][1]}": sum(1 for r in fit_rows if r["bin"] == k) for k in range(len(BINS))}
def report(rs, tmap):
    out = {}
    for k in list(range(len(BINS))) + ["all"]:
        g = rs if k == "all" else sel(rs, lambda r: r["bin"] == k)
        if not g:
            continue
        P = np.concatenate([C.softmax((r["L"][r["y"] >= 0] + b0 * T0) / (T0 if tmap is None else tmap[r["bin"]])) for r in g])
        y = np.concatenate([r["y"][r["y"] >= 0] for r in g])
        top, pr = P.max(-1), P.argmax(-1)
        out["all" if k == "all" else f"{BINS[k][0]}-{BINS[k][1]}"] = {"boards": len(g), "squares": int(len(y)), "err_rate": float((pr != y).mean()), "ece": float(ece_of(P, y)), "mean_conf": float(top.mean()),
                                                                       "wrong_at_p>=0.9": int(((pr != y) & (top >= 0.9)).sum()), "squares_at_p>=0.9": int((top >= 0.9).sum()), "wrong_at_p>=0.97": int(((pr != y) & (top >= 0.97)).sum())}
    return out
res["held_out_before_global_T"] = report(held_rows, None)
res["held_out_after_T_per_bin"] = report(held_rows, Tbin)
json.dump(res, open(outp, "w"), indent=1)
print(json.dumps({k: res[k] for k in ("n_boards", "elevation_of_held_boards", "T_global", "T_per_bin_fit_half", "fit_boards_per_bin")}))
for k in ("modes_by_bin_held_out_human45", "modes_by_bin_fenit_chessq_context", "held_out_before_global_T", "held_out_after_T_per_bin"):
    print(k)
    for b, v in res[k].items():
        print("  ", b, json.dumps(v))
