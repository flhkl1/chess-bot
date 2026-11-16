# ruff: noqa: SIM115
"""T6: hidden squares. On the ChessReD2K test photos (BASE model, ground-truth corners, predictions from results/pieces/real/base/eval/preds.pkl), a square is 'hidden'
if it lies behind a tall piece as seen from the camera: for every occupied square s with piece height h (in squares: K 2.0, Q 1.8, B 1.55, N 1.4, R 1.25, P 1.1; typical
ratios, an ASSUMPTION), squares whose centre is within 0.5 square laterally of the horizontal view ray through s, at ray distance in (0.5, h/tan(elevation) + 0.5] behind s,
are hidden. Elevation/azimuth = corner-based estimates (angles json). Compare 13-class accuracy on hidden vs other squares (all squares; occupied only; empty only),
bootstrap CI over photos. Pieces from the ground-truth labels."""
import json
import pickle
import sys

import numpy as np

sys.path[:0] = ["src/data", "src/board"]
from chessred import ChessReD

ds = ChessReD("data/chessred")
ang = {a["iid"]: a for a in json.load(open("results/pieces/real/chessred2k_angles.json"))}
P = pickle.load(open("results/pieces/real/base/eval/preds.pkl", "rb"))[("gt", "lum")]
test = sorted(set(ds.split_ids("chessred2k/test")) & set(P))
H = {1: 1.1, 2: 1.4, 3: 1.55, 4: 1.25, 5: 1.8, 6: 2.0}
rows = []
for iid in test:
    y = ds.labels(iid)
    typ, side = P[iid]
    pred = np.where(typ == 0, 0, typ + 6 * (side == 1))
    a = ang[iid]
    el, az = np.radians(a["elev"]), np.radians(a["az"])
    v = np.array([-np.sin(az), np.cos(az)])  # horizontal view direction in board coords (x = files, y = ranks)
    hid = np.zeros(64, bool)
    cen = np.array([[f + 0.5, r + 0.5] for r in range(8) for f in range(8)])
    for s in range(64):
        t = y[s]
        if t == 0:
            continue
        h = H[t if t <= 6 else t - 6]
        d = h / np.tan(el)
        rel = cen - cen[s]
        along = rel @ v
        lat = np.abs(rel @ np.array([-v[1], v[0]]))
        hid |= (along > 0.5) & (along <= d + 0.5) & (lat <= 0.5)
    rows.append({"iid": iid, "elev": a["elev"], "hid": hid, "ok": pred == y, "occ": y > 0})
rng = np.random.default_rng(0)


def rate(sel):
    num = np.array([(r["ok"] & sel(r)).sum() for r in rows], float)
    den = np.array([sel(r).sum() for r in rows], float)
    est = num.sum() / den.sum()
    bs = [rng.integers(0, len(rows), len(rows)) for _ in range(1000)]
    ci = [100 * np.percentile([num[b].sum() / max(den[b].sum(), 1) for b in bs], q) for q in (2.5, 97.5)]
    return 100 * est, ci, int(den.sum())


out = {}
for name, sel in (("hidden, all squares", lambda r: r["hid"]), ("other, all squares", lambda r: ~r["hid"]), ("hidden, occupied", lambda r: r["hid"] & r["occ"]), ("other, occupied", lambda r: ~r["hid"] & r["occ"]),
                  ("hidden, empty", lambda r: r["hid"] & ~r["occ"]), ("other, empty", lambda r: ~r["hid"] & ~r["occ"])):
    e, ci, n = rate(sel)
    out[name] = {"acc": e, "ci": ci, "squares": n}
    print(f"{name:22s} {e:6.2f}% (CI {ci[0]:.2f}-{ci[1]:.2f}) n_squares={n}")
for lo, hi in ((15, 30), (30, 40), (40, 50), (50, 80)):
    sub = [r for r in rows if lo <= r["elev"] < hi]
    hv = sum((r["ok"] & r["hid"]).sum() for r in sub) / max(sum(r["hid"].sum() for r in sub), 1)
    ov = sum((r["ok"] & ~r["hid"]).sum() for r in sub) / max(sum((~r["hid"]).sum() for r in sub), 1)
    print(f"elev {lo}-{hi}: photos {len(sub)} hidden squares {sum(r['hid'].sum() for r in sub)} hidden acc {100 * hv:.2f}% other {100 * ov:.2f}%")
    out[f"elev {lo}-{hi}"] = {"photos": len(sub), "hidden_acc": 100 * hv, "other_acc": 100 * ov}
json.dump(out, open("results/pieces/real/stress/t6_hidden.json", "w"), indent=1)
