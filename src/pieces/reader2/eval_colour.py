"""Before/after of the board-level relative colour step (colour_v1) on an eval13 dump.
  python eval_colour.py EVAL13_BASE ITEMS_JSON CALIB_JSON OUT_JSON
Per source: n boards, exact boards and side flips (right type, wrong colour) and type errors, for (a) the 13-class reader as is (argmax),
(b) the same type predictions with colour decided at board level by colour_v1; fraction of boards where colour was DECIDED; and for the boards
the 13-class reader got a colour wrong on ('flipped boards'). Corners are the item's (ground-truth) corners. Thresholds in colour_v1 are fixed a priori."""
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import calibrate as C
import colour_v1 as CV

base, items_path, calib, outp = sys.argv[1:5]
ANCHOR = sys.argv[5] if len(sys.argv) > 5 else "hard"  # hard = v1 as first run (kings forced apart), soft = v1b (kings are a check)
Z = np.load(base + ".npz")["logits"]
M = json.load(open(base + ".meta.json"))
items = {x["id"]: x for x in json.load(open(items_path))}
c = json.load(open(calib))["T_plus_class_bias"]
P13 = C.apply(Z, c["T"], np.array(c["bias"]))
rows = []
for i, m in enumerate(M):
    it = items[m["id"]]
    y = np.array(it["y"])
    im = cv2.imread(it["path"])
    P, info = CV.read_board(im, np.array(it["corners"]), P13[i], anchor=ANCHOR)
    typ = np.stack([P[:, 0]] + [P[:, t] + P[:, t + 6] for t in range(1, 7)], 1).argmax(1)
    new = np.where(typ == 0, 0, typ + 6 * (~info["white_pred"]).astype(int))
    old = P13[i].argmax(-1)
    valid = y >= 0
    rows.append({"src": it.get("src", ""), "old": old, "new": new, "y": y, "valid": valid, "decided": info["decided"], "sep": info["sep"], "dL": info["dL"], "id": m["id"],
                 "case": info.get("case", ""), "conf_new": float(np.exp(np.log(np.clip(P.max(-1), 1e-12, 1)).sum())), "conf_old": float(np.exp(np.log(np.clip(P13[i].max(-1), 1e-12, 1)).sum()))})


def stats(sel):
    n = len(sel)
    if not n:
        return None
    out = {"n_boards": n, "decided_frac": float(np.mean([r["decided"] for r in sel]))}
    for tag in ("old", "new"):
        ex = fl = ty = sq = tot = 0
        for r in sel:
            v, p, y = r["valid"], r[tag], r["y"]
            ex += bool(((p == y) | ~v).all())
            both = v & (p > 0) & (y > 0) & (p != y)
            tY, tP = np.where(y <= 6, y, y - 6), np.where(p <= 6, p, p - 6)
            fl += int((both & (tY == tP)).sum())
            ty += int((both & (tY != tP)).sum())
            sq += int((v & (p != y)).sum())
            tot += int(v.sum())
        out[tag] = {"exact": ex / n, "exact_boards": ex, "side_flips": fl, "type_errors": ty, "wrong_squares": sq, "sq_err": sq / max(tot, 1)}
    return out


res = {}
for s in sorted({r["src"] for r in rows}):
    sel = [r for r in rows if r["src"] == s]
    res[s] = stats(sel)
    fb = [r for r in sel if (((r["valid"]) & (r["old"] > 0) & (r["y"] > 0) & ((r["old"] > 6) != (r["y"] > 6))).sum() > 0)]
    if fb:
        res[s + "|boards_13class_got_a_colour_wrong"] = stats(fb)
    dec = [r for r in sel if r["decided"]]
    if dec and len(dec) < len(sel):
        res[s + "|colour_decided_only"] = stats(dec)
    print(s, json.dumps({k: res[s][k] for k in ("n_boards", "decided_frac")}), "old", {k: res[s]["old"][k] for k in ("exact", "side_flips", "type_errors")}, "new", {k: res[s]["new"][k] for k in ("exact", "side_flips", "type_errors")})
    if fb:
        r = res[s + "|boards_13class_got_a_colour_wrong"]
        print("   boards where 13-class got a colour wrong:", r["n_boards"], "old", {k: r["old"][k] for k in ("exact", "side_flips")}, "new", {k: r["new"][k] for k in ("exact", "side_flips")}, "decided", r["decided_frac"])
from collections import Counter
for s in sorted({r["src"] for r in rows}):
    cc = Counter(r["case"] for r in rows if r["src"] == s)
    if any(cc):
        res[s + "|gate_cases"] = dict(cc)
        print("gate cases", s, dict(cc))
# confident-and-wrong check: boards declared >=0.9 by conf_new that are not exact
for tag in ("old", "new"):
    ck = "conf_" + tag
    dec = [r for r in rows if r[ck] >= 0.9]
    wrong = [r for r in dec if not ((r[tag] == r["y"]) | ~r["valid"]).all()]
    res["declared_0.9_" + tag] = {"declared": len(dec), "wrong": len(wrong)}
    print("boards with conf>=0.9:", tag, len(dec), "of which not exact", len(wrong))
json.dump(res, open(outp, "w"), indent=1)
