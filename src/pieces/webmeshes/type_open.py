"""Give the open (unnamed) piece candidates a type from their shape, using the shapes that carry a type in their mesh names as references.

  python -I type_open.py ROOT [REF_ROOT]         ROOT/cand.json -> ROOT/cand_typed.json (REF_ROOT/cand.json adds named shapes as references)

Shape = radius over height (24 bins) + how uneven the outline is around the axis at each height (the king's cross, the knight's head).
Each open shape gets the distance-weighted vote of its 7 nearest references. A file with 5 or more open shapes is treated as a set: types are
assigned jointly (each type about equally often; the commonest shape leans pawn, the tallest leans king) -> tier C. Other open shapes take
their vote when it is clear -> tier D. Shapes far from every reference stay open. The printed leave-one-file-out table says how far to trust this;
every result still goes through the contact-sheet gate.
"""
import collections
import json
import sys

import numpy as np
from scipy.optimize import linear_sum_assignment

T = "PNBRQK"
K_NN, FAR = 7, 0.30


def feat(g):
    return np.r_[np.array(g["prof"]), 2.0 * np.array(g["asym_bins"])]


def vote(x, X, y, skip=None):
    d = np.linalg.norm(X - x, axis=1)
    if skip is not None:
        d = np.where(skip, np.inf, d)
    o = np.argsort(d)[:K_NN]
    p = np.zeros(6)
    for i in o:
        if np.isfinite(d[i]):
            p[y[i]] += 1.0 / (d[i] + 0.03)
    return p / max(p.sum(), 1e-9), float(d[o[0]])


if __name__ == "__main__":
    root = sys.argv[1]
    recs = json.load(open(f"{root}/cand.json"))
    pool = recs + (json.load(open(f"{sys.argv[2]}/cand.json")) if len(sys.argv) > 2 else [])  # optional second root: more named shapes to compare with
    ref = [(r["uid"], g) for r in pool for g in r["groups"] if g["tier"] == "A" and (g["type"] == "N" or g["asym"] < 0.2)]
    X, y, owner = np.array([feat(g) for _, g in ref]), np.array([T.index(g["type"]) for _, g in ref]), np.array([u for u, _ in ref])
    print("references:", len(ref), dict(collections.Counter(g["type"] for _, g in ref)))
    C = np.zeros((6, 6), int)
    for i in range(len(ref)):
        p, _ = vote(X[i], X, y, skip=owner == owner[i])
        C[y[i], p.argmax()] += 1
    print("leave-one-file-out, rows = named type, columns = voted type (%s):" % T)
    for i in range(6):
        print("  ", T[i], C[i].tolist(), "%.0f%%" % (100 * C[i, i] / max(C[i].sum(), 1)))
    print("   all: %.1f%%" % (100 * np.trace(C) / C.sum()))
    n_c = n_d = n_open = 0
    for r in recs:
        opens = [g for g in r["groups"] if g["tier"] == "?"]
        if not opens:
            continue
        V = [vote(feat(g), X, y) for g in opens]
        near = [g for g, (p, d) in zip(opens, V) if d < FAR]
        if len(near) >= 5 and not any(g["type"] for g in r["groups"]):
            P = np.array([p for (p, d) in V if d < FAR])
            cost = -np.log(P + 0.02)
            cnt, rh = np.array([g["count"] for g in near]), np.array([g["rel_h"] for g in near])
            if cnt.max() >= 2 * np.median(cnt):
                cost[cnt.argmax(), 0] -= 1.0
            cost[rh.argmax(), 5] -= 1.0
            cost[rh.argmin(), 0] -= 0.5
            m = int(np.ceil(len(near) / 6))
            row, col = linear_sum_assignment(np.repeat(cost, m, axis=1))
            for i, j in zip(row, col):
                near[i]["type"], near[i]["tier"], near[i]["p"] = T[j // m], "C", round(float(P[i, j // m]), 2)
                n_c += 1
        else:
            for g, (p, d) in zip(opens, V):
                if d < FAR and p.max() >= 0.6:
                    g["type"], g["tier"], g["p"] = T[int(p.argmax())], "D", round(float(p.max()), 2)
                    n_d += 1
        n_open += sum(g["tier"] == "?" for g in opens)
    json.dump(recs, open(f"{root}/cand_typed.json", "w"))
    G = [g for r in recs for g in r["groups"]]
    print("typed as part of a set (C):", n_c, "| typed alone (D):", n_d, "| still open:", n_open)
    print("tiers:", dict(collections.Counter(g["tier"] for g in G)), "| types:", dict(collections.Counter(g["type"] for g in G if g["type"])))
    print("TYPE_DONE")
