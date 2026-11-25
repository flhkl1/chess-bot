"""Score models on the 45 human-labelled boards (GT corners; hidden squares (-1) masked): squares %, pieces right %, exact boards, side flips, per-mode errors, elevation bins,
and paired bootstrap CIs (over boards AND over split groups). Same decode / metrics as percep-model's yolo_human45.py (PR #284): rule-box decode at conf >= 0.25.
  python score_h45.py --items items_h45_split.json --out out.json --yolo NAME=preds.pkl ... --json NAME=file.json:key ... --pairs A:B ...
Halves: h45_fit (17), h45_held (28 = held_seen 4 + held_unseen 24)."""
import argparse
import json
import os
import pickle
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "reader2"))
import ycommon as Y
from failure_gallery import MODES, mode_of

THR = 0.25
BINS = [("<45", 0, 45), ("45-60", 45, 60), ("60-75", 60, 75), (">=75", 75, 91)]


def yolo_preds(items, pkl, thr=THR):
    P = pickle.load(open(pkl, "rb"))
    out = {}
    for it in items:
        d = P[it["id"]]
        cam = Y.camera(np.asarray(it["corners"], float), d["W"], d["H"], it.get("f"))
        k = d["det"]["conf"] >= thr
        out[it["id"]] = Y.decode(cam, (d["W"], d["H"]), d["det"]["xyxy"][k], d["det"]["cls"][k], d["det"]["conf"][k])[0]
    return out


def per_board(y, p):
    y, p = np.asarray(y), np.asarray(p)
    v = y >= 0
    ok = (y == p) | ~v
    occ = v & (y > 0)
    modes = {m: 0 for m in MODES}
    for s in np.where(v & (y != p))[0]:
        modes[mode_of(int(y[s]), int(p[s]))] += 1
    return {"valid": int(v.sum()), "ok": int((ok & v).sum()), "occ": int(occ.sum()), "occ_ok": int((occ & (y == p)).sum()), "exact": int(ok.all()), "flips": modes["side_flip"], "modes": modes}


def agg(rows):
    n = sum(r["valid"] for r in rows)
    o = sum(r["occ"] for r in rows)
    return {"boards": len(rows), "squares_pct": 100 * sum(r["ok"] for r in rows) / max(n, 1), "pieces_right_pct": 100 * sum(r["occ_ok"] for r in rows) / max(o, 1), "exact_boards": sum(r["exact"] for r in rows),
            "side_flips": sum(r["flips"] for r in rows), "wrong_squares": n - sum(r["ok"] for r in rows), "modes": {m: sum(r["modes"][m] for r in rows) for m in MODES}}


def metric(rows, name):
    n = sum(r["valid"] for r in rows)
    o = sum(r["occ"] for r in rows)
    return {"squares": 100 * sum(r["ok"] for r in rows) / max(n, 1), "pieces": 100 * sum(r["occ_ok"] for r in rows) / max(o, 1), "flips": float(sum(r["flips"] for r in rows)), "exact": 100 * np.mean([r["exact"] for r in rows])}[name]


def paired(ra, rb, groups, nb=2000, seed=0):
    """(A - B) on the same boards: point + 95% CI, resampling boards and resampling groups. Positive = A better (flips: A - B, negative = A better)."""
    rng = np.random.default_rng(seed)
    out = {}
    ug = sorted(set(groups))
    gi = {g: [i for i, x in enumerate(groups) if x == g] for g in ug}
    for name in ("squares", "pieces", "exact", "flips"):
        pt = metric(ra, name) - metric(rb, name)
        bb, bg = [], []
        for _ in range(nb):
            b = rng.integers(0, len(ra), len(ra))
            bb.append(metric([ra[i] for i in b], name) - metric([rb[i] for i in b], name))
            gs = rng.integers(0, len(ug), len(ug))
            ix = [i for g in gs for i in gi[ug[g]]]
            bg.append(metric([ra[i] for i in ix], name) - metric([rb[i] for i in ix], name))
        out[name] = {"delta": round(pt, 2), "ci_boards": [round(float(np.percentile(bb, 2.5)), 2), round(float(np.percentile(bb, 97.5)), 2)], "ci_groups": [round(float(np.percentile(bg, 2.5)), 2), round(float(np.percentile(bg, 97.5)), 2)]}
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--items", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--yolo", nargs="*", default=[])
    ap.add_argument("--json", nargs="*", default=[], help="NAME=file.json:key  (list of {id, <key>: 64 preds})")
    ap.add_argument("--pairs", nargs="*", default=[], help="A:B")
    a = ap.parse_args()
    items = json.load(open(a.items))
    preds = {}
    for s in a.yolo:
        n, f = s.split("=")
        preds[n] = yolo_preds(items, f)
    for s in a.json:
        n, fk = s.split("=")
        f, k = fk.rsplit(":", 1)
        preds[n] = {r["id"]: np.asarray(r[k]) for r in json.load(open(f))}
    el = {}
    for it in items:
        import cv2

        W, H = cv2.imread(it["path"]).shape[1::-1]
        el[it["id"]] = Y.view_angles(np.asarray(it["corners"], float), W, H, it.get("f"))[0]
    rows = {n: {it["id"]: per_board(it["y"], preds[n][it["id"]]) for it in items} for n in preds}
    halves = {"h45_fit": [i for i in items if i["src"] == "h45_fit"], "h45_held": [i for i in items if i["src"].startswith("h45_held")], "h45_held_seen": [i for i in items if i["src"] == "h45_held_seen"], "h45_held_unseen": [i for i in items if i["src"] == "h45_held_unseen"]}
    res = {"thr": THR, "table": {}, "paired": {}}
    for h, its in halves.items():
        res["table"][h] = {n: agg([rows[n][i["id"]] for i in its]) for n in preds}
        for bn, lo, hi in BINS:
            b = [i for i in its if lo <= el[i["id"]] < hi]
            if b:
                res["table"][f"{h}|{bn}"] = {n: agg([rows[n][i["id"]] for i in b]) for n in preds}
    for pr in a.pairs:
        A, B = pr.split(":")
        for h in ("h45_held", "h45_fit"):
            its = halves[h]
            res["paired"][f"{A} - {B} | {h}"] = paired([rows[A][i["id"]] for i in its], [rows[B][i["id"]] for i in its], [i["video"] for i in its])
    json.dump({"res": res, "preds": {n: {k: np.asarray(v).tolist() for k, v in p.items()} for n, p in preds.items()}, "elev": el}, open(a.out, "w"))
    for k, v in res["table"].items():
        if "|" in k and False:
            continue
        print("==", k, f"({next(iter(v.values()))['boards']} boards)")
        for n, s in v.items():
            print(f"  {n:22s} squares {s['squares_pct']:5.1f}  pieces {s['pieces_right_pct']:5.1f}  exact {s['exact_boards']:2d}  flips {s['side_flips']:3d}  wrong {s['wrong_squares']:4d}")
    for k, v in res["paired"].items():
        print(k, json.dumps(v))
