"""Evaluate the learned colour model (colour_v2) per source against today's reader, on features extracted with the READER's occupancy/types.
  python eval_v2.py FEATS_NPZ MODEL_PT ITEMS_JSON EVAL13_BASE CALIB_JSON OUT_JSON
Final class per occupied square = colour-agnostic type (merged colour pairs, as extracted) + colour from the model (p_white > 0.5); empty squares = 0.
Compared with the 13-class reader as is (argmax) on the same boards: exact boards, side flips, type errors per source."""
import json
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
import calibrate as C
import colour_v2 as V

feats, model, items_path, base, calib, outp = sys.argv[1:7]
Z, idx = V.boards_from(feats)
net = V.make_model()
net.load_state_dict(torch.load(model))
P = V.predict(net, Z, idx)
items = {x["id"]: x for x in json.load(open(items_path))}
meta = json.load(open(base + ".meta.json"))
mi = {m["id"]: i for i, m in enumerate(meta)}
c = json.load(open(calib))["T_plus_class_bias"]
P13 = C.apply(np.load(base + ".npz")["logits"], c["T"], np.array(c["bias"])).argmax(-1)
MIN_PIECES = 4  # added after the first (replace-colour) run showed lone-piece boards get an arbitrary colour: with fewer pieces there is no relative evidence
rows = []
for b, bid in enumerate(Z["ids"]):
    it = items[bid]
    y = np.array(it["y"])
    j = idx[b]
    new = np.zeros(64, int)
    new[Z["sq"][j]] = Z["typ"][j] + 6 * (P[j] <= 0.5).astype(int)
    # gated variant (same rule as colour v1c): the network's colour stands when it agrees with the model on >= 90% of the pieces,
    # all colours are swapped when it disagrees on >= 90%, the model's colour is used when they are mixed (incoherent) and there are >= MIN_PIECES pieces
    old = P13[mi[bid]]
    sq = Z["sq"][j]
    net_white = (old[sq] >= 1) & (old[sq] <= 6)
    mod_white = P[j] > 0.5
    agree = float((net_white == mod_white).mean())
    gated = old.copy()
    if len(sq) >= MIN_PIECES:
        if agree <= 0.1:
            gated[sq] = np.where(old[sq] <= 6, old[sq] + 6, old[sq] - 6)
        elif agree < 0.9:
            gated[sq] = new[sq]
    rows.append({"src": it.get("src", ""), "y": y, "new": new, "old": old, "gated": gated})


def stat(sel, tag):
    ex = fl = ty = sq = n = 0
    for r in sel:
        v, p, y = r["y"] >= 0, r[tag], r["y"]
        ok = (p == y) | ~v
        ex += ok.all(); sq += (~ok).sum(); n += v.sum()
        both = v & (p > 0) & (y > 0) & (p != y)
        tY, tP = np.where(y <= 6, y, y - 6), np.where(p <= 6, p, p - 6)
        fl += int((both & (tY == tP)).sum()); ty += int((both & (tY != tP)).sum())
    return {"exact": ex / len(sel), "boards": len(sel), "side_flips": fl, "type_errors": ty, "sq_err": sq / max(n, 1)}


res = {}
for s in sorted({r["src"] for r in rows}):
    sel = [r for r in rows if r["src"] == s]
    res[s] = {"old": stat(sel, "old"), "v2": stat(sel, "new"), "v2_gated": stat(sel, "gated")}
    print(f"{s:20s} n={len(sel):4d} old exact {res[s]['old']['exact']:.3f} flips {res[s]['old']['side_flips']:4d} type {res[s]['old']['type_errors']:4d} | v2 exact {res[s]['v2']['exact']:.3f} flips {res[s]['v2']['side_flips']:4d} | v2-gated exact {res[s]['v2_gated']['exact']:.3f} flips {res[s]['v2_gated']['side_flips']:4d} type {res[s]['v2_gated']['type_errors']:4d}")
json.dump(res, open(outp, "w"), indent=1)
